#!/usr/bin/env python3
"""MVP /cmd_vel motor driver (no L1 deadman, no D-pad move).

Safety invariants:
- Independent watchdog_stop.py must run alongside this node (3.0 s heartbeat timeout).
- Invalid or stale (/cmd_vel gap > CMD_VEL_TIMEOUT) commands stop the wheels at 0 rad/s.
- TIMEOUT=0 on the motors means total PC/USB/CAN loss requires the physical e-stop switch.
Stop cleanly with SIGINT / SIGTERM - never SIGKILL.
"""
import argparse
import math
import signal
import socket
import struct
import time

from bench_ds4_four import (
    WHEEL_CAP, collect, confirm_disabled_rest, drain_pending, mix,
    speeds, watchdog_done, watchdog_heartbeat,
)
from bench_single_pulse import read_register
from bench_zero_enable import MOTORS, send
from probe_dm3520_readonly import CAN_FRAME, CAN_RAW_ERR_FILTER, CAN_ERR_MASK, verify_link

# ============================================================
# ユーザーが調整しやすい設定値（受け側の安全上限リミット）
# ※ sensorsub.py の目標速度より少し余裕を持たせて丸め誤差停止を防ぐ
# ※ 実際の車輪指令は bench_ds4_four.WHEEL_CAP (= 6.6 rad/s, モーター定格最大) で頭打ちされます
# ============================================================
TWIST_MAX_LINEAR = 4.55   # /cmd_vel で許容する並進速度上限 [m/s] (0.726 m/s + 余裕)
TWIST_MAX_YAW = 6.80      # /cmd_vel で許容する旋回速度上限 [rad/s] (6.60 rad/s + 余裕)
CMD_VEL_TIMEOUT = 0.50    # /cmd_vel 受信が途絶えた際に速度 0 にする時間 [秒]
# ============================================================

FORWARD_METRES_PER_RAD = 0.110
LEFT_METRES_PER_RAD = 0.097


class TwistDrive:
    """Convert /cmd_vel (Twist) into bounded 4-wheel speeds with freshness check."""

    TIMEOUT = CMD_VEL_TIMEOUT
    MAX_LINEAR = TWIST_MAX_LINEAR
    MAX_YAW = TWIST_MAX_YAW

    def __init__(self):
        self.last = None
        self.wheels = (0.,) * 4

    def on_twist(self, message, now):
        v, w = message.linear, message.angular
        if (
            not all(math.isfinite(value) for value in (v.x, v.y, w.z))
            or v.z != 0.0
            or w.x != 0.0
            or w.y != 0.0
            or max(abs(v.x), abs(v.y)) > self.MAX_LINEAR
            or abs(w.z) > self.MAX_YAW
        ):
            self.last = None
            self.wheels = (0.,) * 4
            return
        self.last = now
        self.wheels = mix(
            v.x / (FORWARD_METRES_PER_RAD * WHEEL_CAP),
            v.y / (LEFT_METRES_PER_RAD * WHEEL_CAP),
            w.z / WHEEL_CAP,
        )

    def command(self, now):
        if self.last is None or now - self.last >= self.TIMEOUT:
            return (0.,) * 4
        return self.wheels


def run():
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.signals import SignalHandlerOptions

    verify_link()
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = rclpy.create_node('harurobo_mvp_drive')
    drive = TwistDrive()
    node.create_subscription(
        Twist, '/cmd_vel', lambda msg: drive.on_twist(msg, time.monotonic()), 1
    )

    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
        can.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_ERR_FILTER, struct.pack('=I', CAN_ERR_MASK))
        can.bind(('can0',))
        can.settimeout(.1)
        try:
            for index, motor in enumerate(MOTORS):
                if index:
                    time.sleep(.0015)
                send(can, motor, disable=True)
            collect(can, 0)
            for motor in MOTORS:
                for rid, expected in ((0x0a, 3), (0x07, 0x10 + motor), (0x23, 4)):
                    if read_register(can, rid, motor) != expected:
                        raise RuntimeError(f'motor {motor}: configuration mismatch')
                vmax = struct.unpack('<f', struct.pack('<I', read_register(can, 0x16, motor)))[0]
                if vmax != 200.:
                    raise RuntimeError(f'motor {motor}: VMAX mismatch')

            confirm_disabled_rest(can, heartbeat=watchdog_heartbeat)
            drain_pending(can)
            speeds(can, (0.,) * 4)
            collect(can, 0)
            for index, motor in enumerate(MOTORS):
                if index:
                    time.sleep(.0015)
                send(can, motor, enable=True)
            collect(can, 1)

            print(
                f'READY: MVP drive (no L1 deadman). '
                f'Limits linear={drive.MAX_LINEAR} m/s, yaw={drive.MAX_YAW} rad/s. Waiting for /cmd_vel.',
                flush=True,
            )
            previous = None
            while rclpy.ok() and not stopping:
                rclpy.spin_once(node, timeout_sec=.005)
                watchdog_heartbeat()
                values = drive.command(time.monotonic())
                speeds(can, values)
                collect(can, 1)
                bucket = tuple(round(v / .05) for v in values)
                if bucket != previous:
                    print(
                        f't={time.monotonic():.3f} wheels={tuple(round(v, 3) for v in values)}',
                        flush=True,
                    )
                    previous = bucket
                time.sleep(.005)
        finally:
            for disable in (False, True):
                for index, motor in enumerate(MOTORS):
                    if index:
                        time.sleep(.0015)
                    try:
                        send(can, motor, disable=disable)
                    except OSError as error:
                        print(f'STOP SEND FAILED {motor}: {error}', flush=True)
            watchdog_done()
            node.destroy_node()
            if rclpy.ok():
                rclpy.try_shutdown()
            for sig, handler in handlers.items():
                signal.signal(sig, handler)
            print('MVP DRIVE ENDED. Turn drive power OFF if finished.', flush=True)


def self_test():
    class Vec:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

    class FakeTwist:
        def __init__(self, vx=0.0, vy=0.0, vz=0.0, wx=0.0, wy=0.0, wz=0.0):
            self.linear = Vec(vx, vy, vz)
            self.angular = Vec(wx, wy, wz)

    drive = TwistDrive()
    assert drive.command(0.0) == (0.,) * 4

    # 0.726 m/s within TWIST_MAX_LINEAR (0.80) must drive at WHEEL_CAP=6.6 rad/s
    drive.on_twist(FakeTwist(vx=0.726), 1.0)
    vx_wheels = drive.command(1.1)
    assert all(abs(w - exp) < 1e-9 for w, exp in zip(vx_wheels, (WHEEL_CAP, WHEEL_CAP, -WHEEL_CAP, -WHEEL_CAP)))

    # 0.726 m/s lateral also caps cleanly at WHEEL_CAP=6.6 rad/s
    drive.on_twist(FakeTwist(vy=0.726), 1.2)
    vy_wheels = drive.command(1.3)
    assert all(abs(w - exp) < 1e-9 for w, exp in zip(vy_wheels, (WHEEL_CAP, -WHEEL_CAP, -WHEEL_CAP, WHEEL_CAP)))

    # Timeout (> CMD_VEL_TIMEOUT) stops cleanly and recovers on next valid message
    assert drive.command(1.2 + CMD_VEL_TIMEOUT + 0.01) == (0.,) * 4
    drive.on_twist(FakeTwist(wz=6.60), 2.0)
    assert drive.command(2.1) == (WHEEL_CAP, WHEEL_CAP, WHEEL_CAP, WHEEL_CAP)

    # Out-of-bounds command stops immediately
    drive.on_twist(FakeTwist(vx=TWIST_MAX_LINEAR + 0.05), 2.2)
    assert drive.command(2.21) == (0.,) * 4
    drive.on_twist(FakeTwist(wz=TWIST_MAX_YAW + 0.05), 2.3)
    assert drive.command(2.31) == (0.,) * 4

    print('PASS: MVP TwistDrive offline tests. No CAN socket opened.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-powered-robot-estop-ready', action='store_true')
    parser.add_argument('--twist', action='store_true', help='accepted for compatibility (always Twist mode)')
    args = parser.parse_args()
    try:
        if args.execute_powered_robot_estop_ready:
            run()
        else:
            self_test()
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f'MVP drive stopped: {error}; turn drive power OFF.\n')
    except KeyboardInterrupt:
        parser.exit(1, 'Interrupted; motors stopped.\n')


if __name__ == '__main__':
    main()
