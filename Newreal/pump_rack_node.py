#!/usr/bin/env python3
"""PS4 /joy -> slcan-pump (pump ch 4 + rack ch 2/3) unified node for Newreal.

- Pump (MAS ch 4, 0x221 DLC 2): R1 (buttons[10]) toggle ON (7F FF) / OFF (00 01).
  Requires R1 release after startup or Joy 150 ms timeout recovery.
- Rack (MAS ch 2/3, 0x218 DLC 8): D-pad only (no R2 interlock), single direction only.
  Requires all D-pad buttons released after startup or Joy 100 ms timeout recovery.
- E-stop clear (0x001 DLC 3, 63 6C 72): Never auto-sent; sent only on explicit
  OPTIONS (buttons[6]) press while D-pad is neutral (or via --clear-estop CLI).
- Sends both frames every 20 ms on a steady-time timer; sends zero/stop on startup & shutdown.
- Monitors 0x322/0x323/0x324 feedback per channel.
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

BUTTON_CLEAR_ESTOP = 6          # OPTIONS ボタン: CAN E-stop 解除 (0x001 送信)
BUTTON_PUMP_R1 = 10             # R1 ボタン: ポンプ ON/OFF 切替
BUTTON_DPAD_UP = 11             # 十字キー 上: ラック縦 (+)
BUTTON_DPAD_DOWN = 12           # 十字キー 下: ラック縦 (-)
BUTTON_DPAD_LEFT = 13           # 十字キー 左: ラック前後 (+)
BUTTON_DPAD_RIGHT = 14          # 十字キー 右: ラック前後 (-)

PUMP_JOY_TIMEOUT_S = 0.15       # ポンプの /joy 途絶タイムアウト [秒] (150 ms)
RACK_JOY_TIMEOUT_S = 0.10       # ラックの /joy 途絶タイムアウト [秒] (100 ms)
RACK_STALE_STAMP_S = 0.20       # /joy ヘッダ時刻の古さ許容上限 [秒]
CONTROL_PERIOD_S = 0.02         # CAN 再送周期 [秒] (20 ms = 50 Hz)
FB_WARN_INTERVAL_S = 2.0        # E-stop/計測無効警告の再出力間隔 [秒]
ESTOP_CLEAR_CHECK_DELAY_S = 0.25  # E-stop 解除送信後の状態確認待ち時間 [秒]
# ============================================================

CAN_FRAME = struct.Struct('=IB3x8s')
CAN_RAW_FILTER = 1
CAN_RAW_ERR_FILTER = 2
CAN_SFF_MASK = 0x7FF
CAN_ERR_FLAG = 0x20000000
CAN_ERR_MASK = 0x1FFFFFFF

PUMP_ON_WORD = b'\x7f\xff'
PUMP_OFF_WORD = b'\x00\x01'
ESTOP_CLEAR_ID = 0x001
ESTOP_CLEAR_DATA = b'clr'  # 0x63 0x6c 0x72


def pack_can_frame(can_id: int, payload: bytes) -> bytes:
    if not 0 <= can_id <= CAN_SFF_MASK:
        raise ValueError(f'Standard 11-bit CAN ID required, got {can_id:#x}')
    if not 0 <= len(payload) <= 8:
        raise ValueError(f'DLC must be 0..8, got {len(payload)}')
    return CAN_FRAME.pack(can_id, len(payload), payload.ljust(8, b'\x00'))


def estop_clear_frame() -> tuple[int, bytes]:
    """Encode MAS-CAN E-stop clear frame (0x001, DLC 3, 'clr' = 63 6C 72)."""
    return ESTOP_CLEAR_ID, ESTOP_CLEAR_DATA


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


class EstopClearGate:
    """OPTIONS edge trigger to send 0x001 CAN E-stop clear while D-pad is neutral."""

    def __init__(self, timeout_s: float = PUMP_JOY_TIMEOUT_S):
        self.timeout_s = timeout_s
        self.released_seen = False
        self.prev_pressed = False
        self.last_joy_at = None

    def reset(self):
        self.released_seen = False
        self.prev_pressed = False

    def expire(self, now: float):
        if self.last_joy_at is not None and (now - self.last_joy_at) > self.timeout_s:
            self.reset()
            self.last_joy_at = None

    def on_joy(self, pressed: bool, dpad_neutral: bool, now: float, valid: bool = True) -> str | None:
        """Return 'clear', 'blocked_dpad', or None."""
        self.expire(now)
        if not valid:
            self.reset()
            return None
        self.last_joy_at = now
        if not pressed:
            self.released_seen = True
            self.prev_pressed = False
            return None
        rising = pressed and not self.prev_pressed
        self.prev_pressed = True
        if not self.released_seen or not rising:
            return None
        return 'clear' if dpad_neutral else 'blocked_dpad'


def classify_feedback(fb: dict, pump_channel: int) -> tuple[str, str]:
    """Return (state_key, human_message) for a decoded 0x322/0x323/0x324 frame."""
    cid = fb['can_id']
    status = fb['status']
    dlc = fb['dlc']
    if cid in (0x322, 0x323):
        ch = 2 if cid == 0x322 else 3
        if fb['can_estop'] and dlc < 8:
            return (
                'estop_invalid',
                f'ラック ch{ch} (0x{cid:03x}): CAN E-stop保持/計測無効 '
                f'(status=0x{status:02x}, dlc={dlc})。'
                f'C610電源・緑ランプID・CAN2配線を確認後、OPTIONSボタンまたは --clear-estop で解除してください。',
            )
        if fb['can_estop']:
            return (
                'estop',
                f'ラック ch{ch} (0x{cid:03x}): CAN E-stop保持中 '
                f'(status=0x{status:02x}, dlc={dlc})。OPTIONSボタンまたは --clear-estop で解除してください。',
            )
        if dlc < 8:
            return (
                'invalid',
                f'ラック ch{ch} (0x{cid:03x}): C610計測無効/保護停止 '
                f'(status=0x{status:02x}, dlc={dlc})。C610電源・緑ランプID・CAN2配線を確認してください。',
            )
        return ('ok', f'ラック ch{ch} (0x{cid:03x}): 正常復帰 (status=0x{status:02x}, dlc={dlc})')
    if fb['can_estop']:
        return (
            'estop',
            f'ポンプ ch{pump_channel} (0x{cid:03x}): CAN E-stop保持中 '
            f'(status=0x{status:02x}, dlc={dlc})。OPTIONSボタンまたは --clear-estop で解除してください。',
        )
    return ('ok', f'ポンプ ch{pump_channel} (0x{cid:03x}): 正常復帰 (status=0x{status:02x}, dlc={dlc})')


def open_slcan_socket(interface: str) -> socket.socket:
    can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    filters = b''.join(struct.pack('=II', cid, CAN_SFF_MASK) for cid in (0x322, 0x323, 0x324))
    can.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_FILTER, filters)
    can.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_ERR_FILTER, struct.pack('=I', CAN_ERR_MASK))
    can.bind((interface,))
    can.setblocking(False)
    return can


def clear_estop_once(interface: str = SLCAN_INTERFACE, pump_channel: int = PUMP_CHANNEL, wait_s: float = 0.5) -> int:
    """Send a single 0x001 CAN E-stop clear frame and report feedback on stdout."""
    cid, data = estop_clear_frame()
    with open_slcan_socket(interface) as can:
        can.send(pack_can_frame(cid, data))
        print(f"CAN E-stop解除送信: {interface} ({cid:#05x} {data.hex(' ')})")
        latest: dict[int, tuple[str, str]] = {}
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            try:
                packet = can.recv(CAN_FRAME.size)
            except BlockingIOError:
                time.sleep(0.01)
                continue
            rx_id, dlc, raw = CAN_FRAME.unpack(packet)
            if rx_id & CAN_ERR_FLAG:
                continue
            fb = decode_feedback(rx_id, dlc, raw[:dlc])
            if fb is not None:
                latest[rx_id] = classify_feedback(fb, pump_channel)
    if not latest:
        print('WARN: 応答フレーム (0x322/0x323/0x324) を受信できませんでした。CAN1配線と基板電源を確認してください。')
        return 1
    failed = False
    for rx_id in sorted(latest):
        state, msg = latest[rx_id]
        print(f'  [{state.upper()}] {msg}')
        if state != 'ok':
            failed = True
    return 1 if failed else 0


def run(interface: str = SLCAN_INTERFACE, channel: int = PUMP_CHANNEL, dry_run: bool = False,
        collection_config=None):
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
            self.estop_clear = EstopClearGate(PUMP_JOY_TIMEOUT_S)
            self.fb_state: dict[int, str] = {}
            self.fb_last_warn_at: dict[int, float] = {}
            self.pending_clear_check_at: float | None = None
            self.last_state = None
            self.bridge = None
            if collection_config:
                from ball_auto_approach.rack_bridge import RackBridge
                if self.pump_channel != 4:
                    raise ValueError('Collection requires pump channel 4')
                self.bridge = RackBridge(self, collection_config)
                self.get_logger().info('Collection mode: manual rack, R1 and OPTIONS disabled')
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
                f'pump=ch{self.pump_channel}(R1) rack=ch2/3(D-pad) clear=OPTIONS'
            )

        def stamp_valid(self, stamp) -> bool:
            stamp_s = stamp.sec + stamp.nanosec * 1e-9
            ros_now = self.get_clock().now().nanoseconds * 1e-9
            return stamp_s > 0.0 and -0.05 <= (ros_now - stamp_s) <= RACK_STALE_STAMP_S

        def send_estop_clear(self, now: float):
            cid, data = estop_clear_frame()
            self.rack.reset()
            self.get_logger().info(
                f"CAN E-stop解除送信: ({cid:#05x} {data.hex(' ')})。フィードバックを確認します..."
            )
            if self.can is None:
                return
            try:
                self.can.send(pack_can_frame(cid, data))
                self.pending_clear_check_at = now + ESTOP_CLEAR_CHECK_DELAY_S
            except OSError as error:
                self.get_logger().error(f'CAN E-stop解除送信失敗: {error}')

        def check_clear_result(self):
            self.pending_clear_check_at = None
            rack_ids = (0x322, 0x323)
            missing = [cid for cid in rack_ids if cid not in self.fb_state]
            bad = [cid for cid in rack_ids if cid in self.fb_state and self.fb_state[cid] != 'ok']
            if not missing and not bad:
                self.get_logger().info('CAN E-stop解除成功: ラック ch2/ch3 は正常復帰しました。')
                return
            details = []
            for cid in rack_ids:
                ch = 2 if cid == 0x322 else 3
                st = self.fb_state.get(cid, 'no_fb')
                details.append(f'ch{ch}={st}')
            self.get_logger().warning(
                f"CAN E-stop解除後も未復帰 ({', '.join(details)})。"
                f'C610電源・緑ランプID・CAN2配線を確認してください。'
            )

        def on_joy(self, msg: Joy):
            now = time.monotonic()
            required_buttons = (
                BUTTON_CLEAR_ESTOP,
                BUTTON_PUMP_R1,
                BUTTON_DPAD_UP,
                BUTTON_DPAD_DOWN,
                BUTTON_DPAD_LEFT,
                BUTTON_DPAD_RIGHT,
            )
            valid_buttons = (
                len(msg.buttons) > max(required_buttons)
                and all(msg.buttons[i] in (0, 1) for i in required_buttons)
            )
            if self.bridge:
                self.bridge.joy(msg, valid_buttons and self.stamp_valid(msg.header.stamp))
                return
            if not valid_buttons:
                self.pump.on_joy(False, now, valid=False)
                self.rack.on_joy((False, False, False, False), now, valid=False)
                self.estop_clear.on_joy(False, True, now, valid=False)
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

            dpad_neutral = not any(dpad)
            clear_action = self.estop_clear.on_joy(
                msg.buttons[BUTTON_CLEAR_ESTOP] == 1,
                dpad_neutral and rack_valid,
                now,
                valid=True,
            )
            if clear_action == 'clear':
                self.send_estop_clear(now)
            elif clear_action == 'blocked_dpad':
                self.get_logger().warning(
                    '十字キーを押したままでは E-stop 解除できません。十字キーを離してから OPTIONS を押してください。',
                    throttle_duration_sec=1.0,
                )

        def drain_feedback(self, now: float):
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
                    if self.bridge:
                        self.bridge.fault = True
                    self.get_logger().warning(
                        f'CANバスエラーフレーム mask={cid & CAN_ERR_MASK:#010x} data={data[:dlc].hex(" ")}',
                        throttle_duration_sec=2.0,
                    )
                    continue
                fb = decode_feedback(cid, dlc, data[:dlc])
                if fb is None:
                    continue
                if self.bridge:
                    self.bridge.feedback(fb, now)
                state, text = classify_feedback(fb, self.pump_channel)
                prev_state = self.fb_state.get(cid)
                self.fb_state[cid] = state
                if state == 'ok':
                    if prev_state is not None and prev_state != 'ok':
                        self.get_logger().info(text)
                        self.fb_last_warn_at.pop(cid, None)
                    continue
                last_warn = self.fb_last_warn_at.get(cid)
                if prev_state != state or last_warn is None or (now - last_warn) >= FB_WARN_INTERVAL_S:
                    self.get_logger().warning(text)
                    self.fb_last_warn_at[cid] = now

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
                if self.bridge:
                    self.bridge.fault = True
                self.get_logger().error(f'CAN送信失敗: {error}', throttle_duration_sec=1.0)

        def tick(self):
            now = time.monotonic()
            self.drain_feedback(now)
            if self.bridge:
                self.send_outputs(*self.bridge.tick(now))
                return
            if self.pending_clear_check_at is not None and now >= self.pending_clear_check_at:
                self.check_clear_result()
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
    assert estop_clear_frame() == (0x001, bytes.fromhex('636c72'))

    packed = pack_can_frame(0x221, b'\x7f\xff')
    cid, dlc, buf = CAN_FRAME.unpack(packed)
    assert cid == 0x221 and dlc == 2 and buf[:2] == b'\x7f\xff'

    packed_clr = pack_can_frame(*estop_clear_frame())
    cid, dlc, buf = CAN_FRAME.unpack(packed_clr)
    assert cid == 0x001 and dlc == 3 and buf[:3] == b'clr'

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

    # 4. Feedback decoding & classification (37 [3] CAN E-stop vs 11 [8] / 13 [5] normal stop)
    fb_estop = decode_feedback(0x322, 3, bytes.fromhex('370000'))
    assert fb_estop is not None and fb_estop['can_estop'] is True
    assert classify_feedback(fb_estop, 4)[0] == 'estop_invalid'
    fb_estop_only = decode_feedback(0x323, 8, bytes.fromhex('3100000000000000'))
    assert fb_estop_only is not None and classify_feedback(fb_estop_only, 4)[0] == 'estop'
    fb_invalid_only = decode_feedback(0x322, 3, bytes.fromhex('170000'))
    assert fb_invalid_only is not None and classify_feedback(fb_invalid_only, 4)[0] == 'invalid'
    fb_ok = decode_feedback(0x322, 8, bytes.fromhex('1100000000000000'))
    assert fb_ok is not None and fb_ok['can_estop'] is False and fb_ok['stopped'] is True
    assert classify_feedback(fb_ok, 4)[0] == 'ok'
    fb_pump = decode_feedback(0x324, 5, bytes.fromhex('1300000000'))
    assert fb_pump is not None and fb_pump['stopped'] is True and fb_pump['duty_raw'] == 0
    assert classify_feedback(fb_pump, 4)[0] == 'ok'

    # 5. EstopClearGate safety checks (release-first, D-pad neutral required, timeout re-arm)
    clear_gate = EstopClearGate(timeout_s=0.15)
    assert clear_gate.on_joy(True, True, 0.0) is None   # Held at startup -> ignore
    assert clear_gate.on_joy(False, True, 0.02) is None
    assert clear_gate.on_joy(True, False, 0.04) == 'blocked_dpad'  # D-pad held -> block
    assert clear_gate.on_joy(True, True, 0.06) is None             # Must release first
    assert clear_gate.on_joy(False, True, 0.08) is None
    assert clear_gate.on_joy(True, True, 0.10) == 'clear'          # Clean rising edge -> clear
    assert clear_gate.on_joy(True, True, 0.12) is None             # Held -> no repeat
    assert clear_gate.on_joy(True, True, 0.30) is None             # > 150ms timeout -> requires release
    assert clear_gate.on_joy(False, True, 0.32) is None
    assert clear_gate.on_joy(True, True, 0.34) == 'clear'

    print('PASS: pump_rack_node offline protocol and state-machine tests. No CAN socket opened.')


def monitor_positions(interface):
    """Print current encoder counts without sending any CAN commands."""
    import select
    with open_slcan_socket(interface) as bus:
        while True:
            samples = {}
            end = time.monotonic() + .25
            while time.monotonic() < end:
                if not select.select([bus], [], [], max(0., end-time.monotonic()))[0]:
                    break
                cid, dlc, data = CAN_FRAME.unpack(bus.recv(CAN_FRAME.size))
                if cid in (0x322, 0x323):
                    fb = decode_feedback(cid, dlc, data)
                    samples[cid] = (fb['pos_raw'] if fb and 'pos_raw' in fb
                                    and not fb['status'] & 0x2f else 'invalid')
            print('ch2:', samples.get(0x322, 'missing'), 'ch3:', samples.get(0x323, 'missing'),
                  flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', default=SLCAN_INTERFACE, help='SocketCAN interface name')
    parser.add_argument('--channel', type=int, default=PUMP_CHANNEL, help='Pump MAS channel (default: 4)')
    parser.add_argument('--dry-run', action='store_true', help='ROS 2 /joy only; do not open CAN')
    parser.add_argument('--collection-config', help='Use exclusive collection mode with calibrated axis JSON')
    parser.add_argument('--read-positions', action='store_true', help='Receive encoder counts only')
    parser.add_argument('--clear-estop', action='store_true', help='Send 0x001 CAN E-stop clear once and exit')
    parser.add_argument('--self-test', action='store_true', help='Run offline unit tests and exit')
    args, _ = parser.parse_known_args()
    if args.read_positions:
        if args.clear_estop or args.dry_run or args.collection_config:
            parser.error('Use --read-positions on its own')
        try:
            monitor_positions(args.interface)
        except KeyboardInterrupt:
            pass
        return
    if args.clear_estop and (args.collection_config or args.dry_run):
        parser.error('E-stop clear is separate from collection and dry-run')

    if args.self_test:
        self_test()
        return
    if args.clear_estop:
        raise SystemExit(clear_estop_once(interface=args.interface, pump_channel=args.channel))
    run(interface=args.interface, channel=args.channel, dry_run=args.dry_run,
        collection_config=args.collection_config)


if __name__ == '__main__':
    main()
