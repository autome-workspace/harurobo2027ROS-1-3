#!/usr/bin/env python3
"""PS4 /joy -> slcan-pump (pump ch 4 + rack ch 2/3) unified node for Newreal.

- Pump (MAS ch 4, 0x221 DLC 2): R1 (buttons[10]) toggle ON (7F FF) / OFF (00 01).
  Requires R1 release after startup or Joy 150 ms timeout recovery.
- Rack (MAS ch 2/3, 0x218 DLC 8): D-pad only (no R2 interlock), single direction only.
  Requires all D-pad buttons released after startup or Joy 100 ms timeout recovery.
- Sends both frames every 20 ms on a steady-time timer; sends zero/stop on startup & shutdown.
- Monitors 0x322/0x323/0x324 feedback (never auto-sends 0x001 CAN E-stop clear).
"""
import argparse
import signal
import socket
import struct
import time

# ============================================================
# ユーザーが調整しやすい設定値（ポンプ・ラック）
# ============================================================
SLCAN_INTERFACE = 'slcan-pump'  # WeAct USB2CANV2 の SocketCAN インターフェース名
PUMP_CHANNEL = 4                # ポンプ MAS ch（ch 4 -> ID 0x221, 状態 0x324）

VERTICAL_SPEED = 10             # ラック縦軸 (ch 2) の指令値（大きさ）
HORIZONTAL_SPEED = 10           # ラック前後軸 (ch 3) の指令値（大きさ）
VERTICAL_SIGN = 1               # 縦軸の向き（1 または -1。逆なら -1 に変更）
HORIZONTAL_SIGN = 1             # 前後軸の向き（1 または -1。逆なら -1 に変更）

BUTTON_PUMP_R1 = 10             # R1 ボタン: ポンプ ON/OFF 切替
BUTTON_DPAD_UP = 11             # 十字キー 上: ラック縦 (+)
BUTTON_DPAD_DOWN = 12           # 十字キー 下: ラック縦 (-)
BUTTON_DPAD_LEFT = 13           # 十字キー 左: ラック前後 (+)
BUTTON_DPAD_RIGHT = 14          # 十字キー 右: ラック前後 (-)

PUMP_JOY_TIMEOUT_S = 0.15       # ポンプの /joy 途絶タイムアウト [秒] (150 ms)
RACK_JOY_TIMEOUT_S = 0.10       # ラックの /joy 途絶タイムアウト [秒] (100 ms)
RACK_STALE_STAMP_S = 0.20       # /joy ヘッダ時刻の古さ許容上限 [秒]
CONTROL_PERIOD_S = 0.02         # CAN 再送周期 [秒] (20 ms = 50 Hz)
# ============================================================

CAN_FRAME = struct.Struct('=IB3x8s')
CAN_RAW_FILTER = 1
CAN_RAW_ERR_FILTER = 2
CAN_SFF_MASK = 0x7FF
CAN_ERR_FLAG = 0x20000000
CAN_ERR_MASK = 0x1FFFFFFF

PUMP_ON_WORD = b'\x7f\xff'
PUMP_OFF_WORD = b'\x00\x01'


def pack_can_frame(can_id: int, payload: bytes) -> bytes:
    if not 0 <= can_id <= CAN_SFF_MASK:
        raise ValueError(f'Standard 11-bit CAN ID required, got {can_id:#x}')
    if not 0 <= len(payload) <= 8:
        raise ValueError(f'DLC must be 0..8, got {len(payload)}')
    return CAN_FRAME.pack(can_id, len(payload), payload.ljust(8, b'\x00'))


def duty_frame(channel: int, active: bool) -> tuple[int, bytes]:
    """Encode MAS duty command (ch 4 -> 0x221, DLC 2, 7F FF / 00 01)."""
    if channel < 0:
        raise ValueError(f'Invalid MAS channel: {channel}')
    if channel == 1:
        raise ValueError('MAS ch 1 (0x220) conflicts with rack frames; use ch 4')
    can_id = 0x220 + (channel // 4)
    slot = channel % 4
    word = PUMP_ON_WORD if active else PUMP_OFF_WORD
    payload = (b'\x00\x00' * slot) + word
    return can_id, payload


def speed_frame(vertical_raw: int, horizontal_raw: int) -> tuple[int, bytes]:
    """Encode rack speed command (0x218, DLC 8, big-endian ch2/ch3)."""
    return 0x218, struct.pack('>hhhh', 0, 0, int(vertical_raw), int(horizontal_raw))


def decode_feedback(can_id: int, dlc: int, data: bytes) -> dict | None:
    """Decode 0x322 (rack vertical), 0x323 (rack horizontal), 0x324 (pump)."""
    if can_id not in (0x322, 0x323, 0x324) or dlc < 1:
        return None
    status = data[0]
    info = {
        'can_id': can_id,
        'dlc': dlc,
        'status': status,
        'fault_detail': bool(status & 0x01),
        'vel_pos_invalid': bool(status & 0x02),
        'current_invalid': bool(status & 0x04),
        'current_limited': bool(status & 0x08),
        'stopped': bool(status & 0x10),
        'can_estop': bool(status & 0x20),
        'cmd_mode': (status >> 6) & 0x03,
    }
    if can_id in (0x322, 0x323) and dlc >= 8:
        current_raw, vel_raw = struct.unpack_from('>hh', data, 1)
        pos_raw = (data[5] << 16) | (data[6] << 8) | data[7]
        info.update(current_raw=current_raw, vel_raw=vel_raw, pos_raw=pos_raw)
    elif can_id == 0x324 and dlc >= 5:
        current_raw, duty_raw = struct.unpack_from('>hh', data, 1)
        info.update(current_raw=current_raw, duty_raw=duty_raw)
    return info


class PumpState:
    """R1 edge-toggle state machine with startup/timeout release-first guard."""

    def __init__(self, timeout_s: float = PUMP_JOY_TIMEOUT_S):
        self.timeout_s = timeout_s
        self.running = False
        self.released_seen = False
        self.prev_pressed = False
        self.last_joy_at = None

    def reset(self):
        self.running = False
        self.released_seen = False
        self.prev_pressed = False

    def expire(self, now: float) -> bool:
        if self.last_joy_at is not None and (now - self.last_joy_at) > self.timeout_s:
            was_running = self.running
            self.reset()
            self.last_joy_at = None
            return was_running
        return False

    def on_joy(self, pressed: bool, now: float, valid: bool = True) -> bool:
        self.expire(now)
        if not valid:
            was_running = self.running
            self.reset()
            return was_running
        self.last_joy_at = now
        if not pressed:
            self.released_seen = True
            self.prev_pressed = False
            return False
        rising = pressed and not self.prev_pressed
        self.prev_pressed = True
        if not self.released_seen:
            return False
        if rising:
            self.running = not self.running
            return True
        return False

    def command(self, now: float) -> bool:
        self.expire(now)
        return self.running


class RackState:
    """D-pad-only single-axis rack controller with timeout & release guard."""

    def __init__(
        self,
        timeout_s: float = RACK_JOY_TIMEOUT_S,
        vertical_speed: int = VERTICAL_SPEED,
        horizontal_speed: int = HORIZONTAL_SPEED,
        vertical_sign: int = VERTICAL_SIGN,
        horizontal_sign: int = HORIZONTAL_SIGN,
    ):
        self.timeout_s = timeout_s
        self.vertical_speed = abs(int(vertical_speed))
        self.horizontal_speed = abs(int(horizontal_speed))
        self.vertical_sign = 1 if vertical_sign >= 0 else -1
        self.horizontal_sign = 1 if horizontal_sign >= 0 else -1
        self.released_seen = False
        self.vertical_raw = 0
        self.horizontal_raw = 0
        self.last_joy_at = None

    def reset(self):
        self.released_seen = False
        self.vertical_raw = 0
        self.horizontal_raw = 0

    def expire(self, now: float):
        if self.last_joy_at is not None and (now - self.last_joy_at) > self.timeout_s:
            self.reset()
            self.last_joy_at = None

    def on_joy(self, dpad: tuple[bool, bool, bool, bool], now: float, valid: bool = True):
        self.expire(now)
        if not valid:
            self.reset()
            return
        self.last_joy_at = now
        up, down, left, right = (bool(v) for v in dpad)
        count = up + down + left + right
        if count == 0:
            self.released_seen = True
            self.vertical_raw = 0
            self.horizontal_raw = 0
            return
        if not self.released_seen or count > 1:
            self.vertical_raw = 0
            self.horizontal_raw = 0
            return
        if up:
            self.vertical_raw = self.vertical_speed * self.vertical_sign
            self.horizontal_raw = 0
        elif down:
            self.vertical_raw = -self.vertical_speed * self.vertical_sign
            self.horizontal_raw = 0
        elif left:
            self.vertical_raw = 0
            self.horizontal_raw = self.horizontal_speed * self.horizontal_sign
        else:
            self.vertical_raw = 0
            self.horizontal_raw = -self.horizontal_speed * self.horizontal_sign

    def command(self, now: float) -> tuple[int, int]:
        self.expire(now)
        return self.vertical_raw, self.horizontal_raw


def open_slcan_socket(interface: str) -> socket.socket:
    can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    filters = b''.join(struct.pack('=II', cid, CAN_SFF_MASK) for cid in (0x322, 0x323, 0x324))
    can.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_FILTER, filters)
    can.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_ERR_FILTER, struct.pack('=I', CAN_ERR_MASK))
    can.bind((interface,))
    can.setblocking(False)
    return can


def run(interface: str = SLCAN_INTERFACE, channel: int = PUMP_CHANNEL, dry_run: bool = False):
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Joy

    class PumpRackNode(Node):
        def __init__(self):
            super().__init__('pump_rack_node')
            self.declare_parameters('', [
                ('interface', interface),
                ('pump_channel', channel),
                ('vertical_speed', VERTICAL_SPEED),
                ('horizontal_speed', HORIZONTAL_SPEED),
                ('vertical_sign', VERTICAL_SIGN),
                ('horizontal_sign', HORIZONTAL_SIGN),
                ('dry_run', dry_run),
            ])
            self.interface = str(self.get_parameter('interface').value)
            self.pump_channel = int(self.get_parameter('pump_channel').value)
            self.dry_run = bool(self.get_parameter('dry_run').value)

            self.pump = PumpState(PUMP_JOY_TIMEOUT_S)
            self.rack = RackState(
                timeout_s=RACK_JOY_TIMEOUT_S,
                vertical_speed=int(self.get_parameter('vertical_speed').value),
                horizontal_speed=int(self.get_parameter('horizontal_speed').value),
                vertical_sign=int(self.get_parameter('vertical_sign').value),
                horizontal_sign=int(self.get_parameter('horizontal_sign').value),
            )
            self.last_state = None
            self.can = None
            if not self.dry_run:
                self.can = open_slcan_socket(self.interface)
                self.send_outputs(False, (0, 0))

            self.create_subscription(Joy, '/joy', self.on_joy, qos_profile_sensor_data)
            self.create_timer(
                CONTROL_PERIOD_S,
                self.tick,
                clock=Clock(clock_type=ClockType.STEADY_TIME),
            )
            mode = 'DRY-RUN (CAN送信なし)' if self.dry_run else f'LIVE ({self.interface})'
            self.get_logger().info(
                f'PumpRackNode started [{mode}] '
                f'pump=ch{self.pump_channel}(R1) rack=ch2/3(D-pad)'
            )

        def stamp_valid(self, stamp) -> bool:
            stamp_s = stamp.sec + stamp.nanosec * 1e-9
            ros_now = self.get_clock().now().nanoseconds * 1e-9
            return stamp_s > 0.0 and -0.05 <= (ros_now - stamp_s) <= RACK_STALE_STAMP_S

        def on_joy(self, msg: Joy):
            now = time.monotonic()
            required_max = max(
                BUTTON_PUMP_R1,
                BUTTON_DPAD_UP,
                BUTTON_DPAD_DOWN,
                BUTTON_DPAD_LEFT,
                BUTTON_DPAD_RIGHT,
            )
            valid_buttons = (
                len(msg.buttons) > required_max
                and all(
                    msg.buttons[i] in (0, 1)
                    for i in (
                        BUTTON_PUMP_R1,
                        BUTTON_DPAD_UP,
                        BUTTON_DPAD_DOWN,
                        BUTTON_DPAD_LEFT,
                        BUTTON_DPAD_RIGHT,
                    )
                )
            )
            if not valid_buttons:
                self.pump.on_joy(False, now, valid=False)
                self.rack.on_joy((False, False, False, False), now, valid=False)
                self.get_logger().warning('不正な /joy ボタン入力を受信したため停止します。', throttle_duration_sec=1.0)
                return

            r1_pressed = msg.buttons[BUTTON_PUMP_R1] == 1
            self.pump.on_joy(r1_pressed, now, valid=True)

            rack_valid = self.stamp_valid(msg.header.stamp)
            dpad = (
                msg.buttons[BUTTON_DPAD_UP] == 1,
                msg.buttons[BUTTON_DPAD_DOWN] == 1,
                msg.buttons[BUTTON_DPAD_LEFT] == 1,
                msg.buttons[BUTTON_DPAD_RIGHT] == 1,
            )
            self.rack.on_joy(dpad, now, valid=rack_valid)
            if not rack_valid:
                self.get_logger().warning('古い /joy タイムスタンプのためラック指令をゼロにします。', throttle_duration_sec=1.0)

        def drain_feedback(self):
            if self.can is None:
                return
            for _ in range(128):
                try:
                    packet = self.can.recv(CAN_FRAME.size)
                except BlockingIOError:
                    return
                except OSError as error:
                    self.get_logger().error(f'CAN受信エラー: {error}', throttle_duration_sec=1.0)
                    return
                cid, dlc, data = CAN_FRAME.unpack(packet)
                if cid & CAN_ERR_FLAG:
                    self.get_logger().warning(
                        f'CANバスエラーフレーム mask={cid & CAN_ERR_MASK:#010x} data={data[:dlc].hex(" ")}',
                        throttle_duration_sec=2.0,
                    )
                    continue
                fb = decode_feedback(cid, dlc, data[:dlc])
                if fb is None:
                    continue
                if fb['can_id'] in (0x322, 0x323):
                    ch = 2 if fb['can_id'] == 0x322 else 3
                    if fb['can_estop'] or fb['dlc'] < 8:
                        self.get_logger().warning(
                            f"ラック ch{ch} (0x{fb['can_id']:03x}): CAN E-stop保持/計測無効 "
                            f"(status=0x{fb['status']:02x}, dlc={fb['dlc']})。"
                            f'C610電源・緑ランプID・CAN2配線を確認してください（自動解除しません）。',
                            throttle_duration_sec=2.0,
                        )
                elif fb['can_id'] == 0x324 and fb['can_estop']:
                    self.get_logger().warning(
                        f"ポンプ ch{self.pump_channel} (0x324): CAN E-stop保持 (status=0x{fb['status']:02x})",
                        throttle_duration_sec=2.0,
                    )

        def send_outputs(self, pump_on: bool, rack_speeds: tuple[int, int]):
            p_id, p_data = duty_frame(self.pump_channel, pump_on)
            r_id, r_data = speed_frame(*rack_speeds)
            state = (pump_on, rack_speeds)
            if state != self.last_state:
                self.get_logger().info(
                    f"送信状態: pump={'ON' if pump_on else 'OFF'} ({p_id:#05x} {p_data.hex(' ')}), "
                    f"rack=(v={rack_speeds[0]:+d}, h={rack_speeds[1]:+d}) ({r_id:#05x} {r_data.hex(' ')})"
                )
                self.last_state = state
            if self.can is None:
                return
            try:
                self.can.send(pack_can_frame(p_id, p_data))
                self.can.send(pack_can_frame(r_id, r_data))
            except OSError as error:
                self.get_logger().error(f'CAN送信失敗: {error}', throttle_duration_sec=1.0)

        def tick(self):
            self.drain_feedback()
            now = time.monotonic()
            pump_on = self.pump.command(now)
            rack_speeds = self.rack.command(now)
            self.send_outputs(pump_on, rack_speeds)

        def destroy_node(self):
            try:
                self.send_outputs(False, (0, 0))
            finally:
                if self.can is not None:
                    self.can.close()
                    self.can = None
            super().destroy_node()

    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    try:
        node = PumpRackNode()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


def self_test():
    # 1. Packet encoding matches handover spec byte-for-byte
    assert duty_frame(4, True) == (0x221, b'\x7f\xff')
    assert duty_frame(4, False) == (0x221, b'\x00\x01')
    assert speed_frame(10, 0) == (0x218, bytes.fromhex('00000000000a0000'))
    assert speed_frame(0, -10) == (0x218, bytes.fromhex('000000000000fff6'))
    assert speed_frame(0, 0) == (0x218, bytes(8))

    packed = pack_can_frame(0x221, b'\x7f\xff')
    cid, dlc, buf = CAN_FRAME.unpack(packed)
    assert cid == 0x221 and dlc == 2 and buf[:2] == b'\x7f\xff'

    # 2. Pump R1 toggle + release-first + 150ms timeout
    pump = PumpState(timeout_s=0.15)
    pump.on_joy(True, 0.0)          # Held at startup -> must not turn on
    assert pump.command(0.01) is False
    pump.on_joy(False, 0.02)        # Released
    pump.on_joy(True, 0.04)         # Edge -> ON
    assert pump.command(0.05) is True
    pump.on_joy(True, 0.10)         # Still held -> remains ON
    assert pump.command(0.11) is True
    pump.on_joy(False, 0.12)        # Released -> remains ON (toggle)
    assert pump.command(0.13) is True
    pump.on_joy(True, 0.14)         # Second press -> OFF
    assert pump.command(0.15) is False
    pump.on_joy(False, 0.16)
    pump.on_joy(True, 0.18)         # ON again
    assert pump.command(0.20) is True
    assert pump.command(0.35) is False  # > 150ms since 0.18 -> forced OFF
    pump.on_joy(True, 0.36)         # Still held after timeout -> must stay OFF until released
    assert pump.command(0.37) is False
    pump.on_joy(False, 0.38)
    pump.on_joy(True, 0.40)
    assert pump.command(0.41) is True

    # 3. Rack D-pad only + single-axis + release-first + 100ms timeout
    rack = RackState(timeout_s=0.10, vertical_speed=10, horizontal_speed=10)
    rack.on_joy((True, False, False, False), 0.0)   # Held at startup -> 0
    assert rack.command(0.01) == (0, 0)
    rack.on_joy((False, False, False, False), 0.02)
    rack.on_joy((True, False, False, False), 0.04)  # Up -> +10 vertical
    assert rack.command(0.05) == (10, 0)
    rack.on_joy((False, True, False, False), 0.06)  # Down -> -10 vertical
    assert rack.command(0.07) == (-10, 0)
    rack.on_joy((False, False, True, False), 0.08)  # Left -> +10 horizontal
    assert rack.command(0.09) == (0, 10)
    rack.on_joy((False, False, False, True), 0.10)  # Right -> -10 horizontal
    assert rack.command(0.11) == (0, -10)
    rack.on_joy((True, False, True, False), 0.12)   # Multi-direction -> (0, 0)
    assert rack.command(0.13) == (0, 0)
    rack.on_joy((False, False, False, True), 0.14)
    assert rack.command(0.26) == (0, 0)             # > 100ms since 0.14 -> timeout zero
    rack.on_joy((True, False, False, False), 0.27)  # Held after timeout -> must release first
    assert rack.command(0.28) == (0, 0)

    # 4. Feedback decoding (37 [3] CAN E-stop vs 11 [8] / 13 [5] normal stop)
    fb_estop = decode_feedback(0x322, 3, bytes.fromhex('370000'))
    assert fb_estop is not None and fb_estop['can_estop'] is True
    fb_ok = decode_feedback(0x322, 8, bytes.fromhex('1100000000000000'))
    assert fb_ok is not None and fb_ok['can_estop'] is False and fb_ok['stopped'] is True
    fb_pump = decode_feedback(0x324, 5, bytes.fromhex('1300000000'))
    assert fb_pump is not None and fb_pump['stopped'] is True and fb_pump['duty_raw'] == 0

    print('PASS: pump_rack_node offline protocol and state-machine tests. No CAN socket opened.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', default=SLCAN_INTERFACE, help='SocketCAN interface name')
    parser.add_argument('--channel', type=int, default=PUMP_CHANNEL, help='Pump MAS channel (default: 4)')
    parser.add_argument('--dry-run', action='store_true', help='ROS 2 /joy only; do not open CAN')
    parser.add_argument('--self-test', action='store_true', help='Run offline unit tests and exit')
    args, _ = parser.parse_known_args()

    if args.self_test:
        self_test()
        return
    run(interface=args.interface, channel=args.channel, dry_run=args.dry_run)


if __name__ == '__main__':
    main()
