"""Optional automatic mode inside the existing pump/rack CAN owner."""
import json
from time import monotonic

from sensor_msgs.msg import JointState
from .common import LATEST
from .rack_axis import Axis
from .collection import TRANSFER_HEIGHT


class RackBridge:
    def __init__(self, node, path):
        with open(path, encoding='utf-8') as src:
            config = json.load(src)
        self.axes = [Axis(**config[key]) for key in ('supply', 'reach')]
        if self.axes[0].stroke != .420 or self.axes[1].stroke != .335:
            raise ValueError('Travel shorter than collection goals')
        self.node = node
        self.fb = {}
        self.goal = None
        self.joy_until = self.until = 0.
        self.fault = False
        self.idle_seen = False
        self.pub = node.create_publisher(JointState, '/collection/joints', 1)
        node.create_subscription(JointState, '/collection/arm_command', self.command, LATEST)

    def stop(self):
        self.goal = None
        self.idle_seen = False

    def joy(self, msg, valid):
        if (valid and msg.buttons[9] == 1 and len(msg.axes) >= 3
                and all(abs(v) <= .12 for v in msg.axes[:3])
                and not any(msg.buttons[i] for i in (1, 6, 10, 11, 12, 13, 14))):
            self.joy_until = monotonic()+.1
        else:
            self.joy_until = 0.
            self.stop()

    def command(self, msg):
        now = monotonic()
        t = msg.header.stamp
        age = self.node.get_clock().now().nanoseconds*1e-9 - (t.sec+t.nanosec*1e-9)
        if not -.02 <= age <= .12 or list(msg.name) != ['supply','reach','vacuum']:
            self.stop()
        elif not msg.position:
            self.stop()
            self.idle_seen = True
        elif (self.idle_seen and now < self.joy_until and len(msg.position) == 3
              and msg.position[2] in (0., 1.)):
            self.goal = tuple(msg.position)
            self.until = now + .12 - max(0., age)
        else:
            self.stop()

    def feedback(self, fb, now):
        key = fb['can_id']
        if (fb['status'] & 0x2f or (key != 0x324 and 'pos_raw' not in fb)
                or (key == 0x324 and 'duty_raw' not in fb)):
            self.fb.pop(key, None)
            if self.goal:
                self.fault = True
            return
        self.fb[key] = now, fb.get('pos_raw')

    def tick(self, now):
        off = False, (0, 0)
        if self.fault or any(k not in self.fb or now-self.fb[k][0] > .12
                             for k in (0x322, 0x323, 0x324)):
            if self.goal:
                self.fault = True
            return off
        pos = [axis.position(self.fb[0x322+i][1]) for i, axis in enumerate(self.axes)]
        if any(not -.004 <= v <= axis.stroke+.004 for v, axis in zip(pos, self.axes)):
            self.fault = True
            self.node.get_logger().error('Rack outside calibrated travel')
            return off
        msg = JointState(name=['supply', 'reach'], position=pos)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(msg)
        if not self.goal:
            return off
        if now >= min(self.until, self.joy_until):
            self.stop()
            return off
        try:
            up, forward = [axis.command(v, target) for axis, v, target
                           in zip(self.axes, pos, self.goal)]
        except ValueError:
            self.fault = True
            return off
        # Extension only at transfer height. Retract before lowering.
        if forward and (forward*self.axes[1].direction < 0 or abs(pos[0]-TRANSFER_HEIGHT) <= .004):
            up = 0
        else:
            forward = 0
            if pos[1] > .004:
                up = 0
        return bool(self.goal[2]), (up, forward)
