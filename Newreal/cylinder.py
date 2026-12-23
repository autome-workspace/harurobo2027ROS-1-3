#!/usr/bin/env python3
"""L1 cylinder preview / explicit SocketCAN output (0x2c0, DLC 8)."""
import argparse
import json
import math
import signal
import socket
import struct
import time
from dataclasses import dataclass

CAN_ID = 0x2C0
PERIOD = 0.02
ZERO = bytes(8)
CAN_FRAME = struct.Struct('=IB3x8s')


@dataclass(frozen=True)
class Target:
    action: str
    horizontal_closed: bool
    vertical_up: bool


# Requested positions, not measured cylinder positions.
STEPS = (
    Target('horizontal_close', True, False),
    Target('vertical_up', True, True),
    Target('vertical_down', True, False),
    Target('horizontal_open', False, False),
)


class CylinderSequence:
    def __init__(self, timeout=0.15):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout must be positive and finite')
        self.timeout = timeout
        self.step = 0
        self.last_joy = None
        self.released = False
        self.pressed = False

    def invalidate(self):
        self.last_joy = None
        self.released = False
        self.pressed = False

    def expire(self, now):
        if self.last_joy is not None and now - self.last_joy >= self.timeout:
            self.invalidate()
            return True
        return False

    def on_joy(self, pressed, now, valid=True):
        self.expire(now)
        if not valid or pressed not in (0, 1):
            self.invalidate()
            return None
        self.last_joy = now
        if not pressed:
            self.released = True
            self.pressed = False
            return None
        rising = not self.pressed
        self.pressed = True
        if not self.released or not rising:
            return None
        target = STEPS[self.step]
        self.step = (self.step + 1) % len(STEPS)
        return target


def payload(channels):
    if len(channels) != 4 or any(type(v) is not int or v not in (0, 1) for v in channels):
        raise ValueError('Each output must contain four integers (0 or 1): CH1..CH4')
    return bytes(channels) + bytes(4)


def load_mapping(path):
    with open(path, encoding='utf-8-sig') as stream:
        mapping = json.load(stream)
    if not isinstance(mapping, dict) or set(mapping) != {s.action for s in STEPS}:
        raise ValueError('Mapping must contain exactly the four action names')
    return {name: payload(values) for name, values in mapping.items()}


class OutputControl:
    """Pure controller: no hardware access; live faults latch until restart."""
    def __init__(self, live=False, mapping=None, test_channel=None, test_seconds=0.5):
        self.sequence = CylinderSequence()
        self.live = live
        self.mapping = mapping
        self.test_channel = test_channel
        self.test_seconds = test_seconds
        self.output = ZERO
        self.test_until = None
        self.fault = None
        self.last_tick = None

    def stop(self, reason):
        self.output = ZERO
        self.test_until = None
        self.sequence.invalidate()
        if self.live:
            self.fault = reason

    def check_timeout(self, now):
        if self.sequence.expire(now):
            self.stop('Joy timeout; restart after checking cylinder positions')

    def on_joy(self, pressed, now, valid=True):
        self.check_timeout(now)
        if not valid or pressed not in (0, 1):
            self.stop('Invalid/stale Joy; restart after checking cylinder positions')
            return None
        if self.fault:
            return None
        target = self.sequence.on_joy(pressed, now)
        if self.test_channel is not None:
            if not pressed:
                self.output = ZERO
                self.test_until = None
            elif target is not None:
                channels = [0] * 4
                channels[self.test_channel - 1] = 1
                self.output = payload(channels)
                self.test_until = now + self.test_seconds
        elif self.mapping is not None and target is not None:
            self.output = self.mapping[target.action]
        return target

    def command(self, now):
        # A scheduling stall may already have tripped the board's 100 ms timeout.
        # Do not restore a previously energized output after such a stall.
        if self.live and self.last_tick is not None and now - self.last_tick >= 0.08:
            self.stop('Control loop stalled; restart after checking cylinder positions')
        self.last_tick = now
        self.check_timeout(now)
        if self.test_until is not None and now >= self.test_until:
            self.output = ZERO
            self.test_until = None
        return self.output


class CanOutput:
    def __init__(self, interface):
        # Prevent two copies of this program writing to the same board/bus.
        import fcntl
        import re
        if not re.fullmatch(r'[A-Za-z0-9_.-]{1,15}', interface):
            raise ValueError('Invalid SocketCAN interface name')
        self.can = None
        self.lock = open(f'/tmp/cylinder-0x2c0-{interface}.lock', 'a')
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self.can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, b'')
            self.can.setblocking(False)
            self.can.bind((interface,))
            self.send(ZERO)
        except BaseException:
            if self.can is not None:
                self.can.close()
            self.lock.close()
            raise

    def send(self, data):
        packet = CAN_FRAME.pack(CAN_ID, 8, data)
        if self.can.send(packet) != len(packet):
            raise OSError('Incomplete CAN frame send')

    def close(self):
        try:
            self.send(ZERO)
        finally:
            self.can.close()
            self.lock.close()


def run(args, mapping):
    # Lazy imports keep --help and --self-test available without ROS.
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Joy

    control = OutputControl(args.live, mapping, args.test_channel, args.test_seconds)
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    class CylinderNode(Node):
        def __init__(self):
            super().__init__('cylinder_sequence')
            self.bus = None
            self.previous_output = None
            self.previous_fault = None
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            self.create_subscription(Joy, args.joy_topic, self.on_joy, qos)
            self.create_timer(PERIOD, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            mode = f'LIVE {args.interface} ID=0x2c0' if args.live else 'PREVIEW (no CAN)'
            detail = (f'CH{args.test_channel}: hold L1, max {args.test_seconds}s'
                      if args.test_channel else 'four-step sequence; OPEN/DOWN initial position required')
            self.get_logger().info(f'{mode}: {detail}. Release L1 first.')
            if args.live:
                self.get_logger().warning('Outputs LOW at startup/fault/exit may cause movement. No position feedback.')
            if mapping:
                for action, data in mapping.items():
                    self.get_logger().info(f'{action}: CH1..4={list(data[:4])}')

        def on_joy(self, msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            valid = (len(msg.buttons) > args.button_index
                     and msg.buttons[args.button_index] in (0, 1)
                     and stamp > 0 and -0.05 <= age <= 0.20)
            pressed = msg.buttons[args.button_index] if valid else 0
            target = control.on_joy(pressed, time.monotonic(), valid)
            if not valid:
                self.get_logger().warning('Invalid/stale Joy ignored.', throttle_duration_sec=1.0)
            if target is not None:
                if args.test_channel:
                    self.get_logger().info(f'TEST CH{args.test_channel} ON (bounded hold)')
                else:
                    mode = 'LIVE' if args.live else 'PREVIEW'
                    self.get_logger().info(
                        f'{mode} {target.action}: horizontal_closed={target.horizontal_closed}, '
                        f'vertical_up={target.vertical_up}; next_step={control.sequence.step + 1}')

        def tick(self):
            data = control.command(time.monotonic())
            if control.fault and control.fault != self.previous_fault:
                self.get_logger().error(control.fault + '; outputs LOW, restart required')
                self.previous_fault = control.fault
            if data != self.previous_output:
                mode = 'TX' if self.bus else 'PREVIEW'
                self.get_logger().info(f'{mode} 0x2c0 DLC=8 {data.hex(" ")}')
                self.previous_output = data
            if self.bus:
                # An error exits the process; never silently resume old outputs.
                self.bus.send(data)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    try:
        node = CylinderNode()
        if args.live:
            node.bus = CanOutput(args.interface)
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=PERIOD)
    finally:
        try:
            if node is not None:
                try:
                    if node.bus:
                        node.bus.close()
                finally:
                    node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.try_shutdown()
            for sig, handler in handlers.items():
                signal.signal(sig, handler)


def self_test():
    seq = CylinderSequence()
    assert seq.on_joy(1, 0.0) is None
    now = 0.01
    for expected in (*STEPS, STEPS[0]):
        assert seq.on_joy(0, now) is None
        assert seq.on_joy(1, now + 0.01) == expected
        assert seq.on_joy(1, now + 0.02) is None
        now += 0.03
    assert seq.on_joy(1, now + 1) is None
    assert seq.step == 1
    seq.on_joy(0, now + 1.01)
    assert seq.on_joy(1, now + 1.02) == STEPS[1]
    seq.on_joy(0, now + 1.03, valid=False)
    assert seq.on_joy(1, now + 1.04) is None
    assert seq.on_joy(2, now + 1.05) is None
    assert payload([1, 0, 1, 0]) == bytes.fromhex('0100010000000000')
    frame = CAN_FRAME.pack(CAN_ID, 8, payload([1, 0, 0, 0]))
    assert len(frame) == 16
    assert CAN_FRAME.unpack(frame) == (0x2C0, 8, bytes.fromhex('0100000000000000'))
    for invalid in ([True, 0, 0, 0], [2, 0, 0, 0], [0, 0], '0000'):
        try:
            payload(invalid)
        except ValueError:
            pass
        else:
            raise AssertionError('Invalid channel state accepted')
    for channel in range(1, 5):
        ctrl = OutputControl(live=True, test_channel=channel)
        ctrl.on_joy(1, 0)
        assert ctrl.command(0) == ZERO
        ctrl.on_joy(0, .01)
        ctrl.on_joy(1, .02)
        expected = bytearray(8)
        expected[channel - 1] = 1
        assert ctrl.command(.02) == expected
        ctrl.on_joy(0, .03)
        assert ctrl.command(.03) == ZERO
        ctrl.on_joy(1, .04)
        for i in range(1, 27):
            now = .04 + i * .02
            ctrl.on_joy(1, now)
            data = ctrl.command(now)
        assert data == ZERO  # max duration; holding cannot retrigger
        ctrl.on_joy(0, now + .01)
        ctrl.on_joy(1, now + .02)
        assert ctrl.command(now + .02) == expected
    mapping = {step.action: payload([int(step.horizontal_closed), int(step.vertical_up), 0, 0])
               for step in STEPS}
    ctrl = OutputControl(live=True, mapping=mapping)
    ctrl.on_joy(0, 0)
    ctrl.on_joy(1, .01)
    assert ctrl.command(.01) == mapping['horizontal_close']
    ctrl.on_joy(0, .02)
    assert ctrl.command(.02) == mapping['horizontal_close']  # sequence holds on release
    ctrl.command(.18)
    assert ctrl.fault and ctrl.output == ZERO
    ctrl.on_joy(0, .19)
    ctrl.on_joy(1, .20)
    assert ctrl.command(.20) == ZERO  # timeout never auto-resumes
    for bad in ('invalid', 'stall'):
        ctrl = OutputControl(live=True, mapping=mapping)
        ctrl.on_joy(0, 0)
        ctrl.on_joy(1, .01)
        ctrl.command(.01)
        if bad == 'invalid':
            ctrl.on_joy(0, .02, valid=False)
        else:
            ctrl.command(.10)
        assert ctrl.fault and ctrl.output == ZERO
    print('PASS: protocol, sequence, startup/hold, all four channels, pulse limit, fault latching. No CAN opened.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-test', action='store_true')
    parser.add_argument('--check-config', action='store_true', help='Validate arguments/config without ROS or CAN')
    parser.add_argument('--button-index', type=int, default=9)
    parser.add_argument('--joy-topic', default='/joy')
    parser.add_argument('--live', action='store_true', help='Enable actual CAN output (Linux only)')
    parser.add_argument('--interface', help='SocketCAN name, e.g. can0 or slcan-pump (not the CAN ID)')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--test-channel', type=int, choices=range(1, 5), help='L1 hold test: one channel only')
    mode.add_argument('--mapping', help='JSON: four action names mapped to CH1..4 arrays')
    parser.add_argument('--test-seconds', type=float, default=0.5, help='Max continuous test ON time (0..0.5s)')
    args = parser.parse_args()
    if args.button_index < 0:
        parser.error('--button-index must be >= 0')
    if not math.isfinite(args.test_seconds) or not 0 < args.test_seconds <= 0.5:
        parser.error('--test-seconds must be > 0 and <= 0.5')
    if args.self_test:
        self_test()
        return
    if args.live and (not args.interface or (args.test_channel is None and not args.mapping)):
        parser.error('--live requires --interface and either --test-channel or --mapping')
    if args.interface and not args.live:
        parser.error('--interface requires --live (omit both for preview)')
    try:
        mapping = load_mapping(args.mapping) if args.mapping else None
    except (OSError, ValueError, TypeError) as error:
        parser.error(str(error))
    if args.check_config:
        print('Configuration valid. No CAN socket opened.')
        return
    try:
        run(args, mapping)
    except (OSError, ValueError) as error:
        parser.exit(1, f'ERROR: {error}. Output stopped; check CAN and restart.\n')


if __name__ == '__main__':
    main()
