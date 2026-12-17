#!/usr/bin/env python3
"""Standalone L1 four-step preview. No CAN, GPIO or valve outputs."""
import argparse
import math
import time
from dataclasses import dataclass


@dataclass(frozen=True)
class Target:
    action: str
    horizontal_closed: bool
    vertical_up: bool


# These are requested positions, not measured cylinder positions.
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
        # Retain the sequence position; do not command a return movement.
        self.last_joy = None
        self.released = False
        self.pressed = False

    def expire(self, now):
        if self.last_joy is not None and now - self.last_joy >= self.timeout:
            self.invalidate()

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


def run(button_index, joy_topic):
    # Lazy imports allow offline tests without a ROS installation.
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Joy

    class CylinderPreviewNode(Node):
        def __init__(self):
            super().__init__('cylinder_sequence_preview')
            self.sequence = CylinderSequence()
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            self.create_subscription(Joy, joy_topic, self.on_joy, qos)
            self.get_logger().info(
                f'PREVIEW ONLY: {joy_topic} buttons[{button_index}]. '
                'Release L1 first. No valve outputs. '
                'Initial physical position must be horizontal OPEN / vertical DOWN.'
            )

        def on_joy(self, msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            valid = (len(msg.buttons) > button_index
                     and msg.buttons[button_index] in (0, 1)
                     and stamp > 0 and -0.05 <= age <= 0.20)
            pressed = msg.buttons[button_index] if valid else 0
            target = self.sequence.on_joy(pressed, time.monotonic(), valid)
            if not valid:
                self.get_logger().warning(
                    'Invalid/stale Joy ignored; release L1 to resume.',
                    throttle_duration_sec=1.0)
            if target is not None:
                self.get_logger().info(
                    f'PREVIEW {target.action}: '
                    f'horizontal_closed={target.horizontal_closed}, '
                    f'vertical_up={target.vertical_up}; '
                    f'next_step={self.sequence.step + 1}'
                )

    rclpy.init()
    node = None
    try:
        node = CylinderPreviewNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


def self_test():
    seq = CylinderSequence()
    assert seq.on_joy(1, 0.0) is None  # Held at startup.
    now = 0.01
    actions = []
    for expected in (*STEPS, STEPS[0]):
        assert seq.on_joy(0, now) is None
        target = seq.on_joy(1, now + 0.01)
        assert target == expected
        actions.append(target.action)
        assert seq.on_joy(1, now + 0.02) is None  # Held/repeated Joy.
        now += 0.03
    assert seq.step == 1
    # A long gap while released must not accept the first reconnect press.
    seq.on_joy(0, now)
    assert seq.on_joy(1, now + 1.0) is None
    assert seq.step == 1
    seq.on_joy(0, now + 1.01)
    assert seq.on_joy(1, now + 1.02) == STEPS[1]
    # Malformed/stale input requires another release, without resetting step.
    assert seq.on_joy(0, now + 1.03, valid=False) is None
    assert seq.on_joy(1, now + 1.04) is None
    assert seq.on_joy(2, now + 1.05) is None
    seq.on_joy(0, now + 1.06)
    assert seq.on_joy(1, now + 1.07) == STEPS[2]
    seq.expire(now + 2.0)
    assert seq.step == 3 and not seq.released
    print('PASS: four steps, wraparound, hold, startup, timeout and invalid input.')
    print(' -> '.join(actions))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-test', action='store_true')
    parser.add_argument('--button-index', type=int, default=9)
    parser.add_argument('--joy-topic', default='/joy')
    args = parser.parse_args()
    if args.button_index < 0:
        parser.error('--button-index must be >= 0')
    if args.self_test:
        self_test()
    else:
        run(args.button_index, args.joy_topic)


if __name__ == '__main__':
    main()
