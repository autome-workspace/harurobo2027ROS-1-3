"""Independent ROS adapter. No connection to the manual drive output."""
from math import atan2, cos, sin, isfinite, hypot
from time import monotonic

from ball_approach_interfaces.msg import BallEstimate
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, Float64, String

from .collection import Collection
from .common import LATEST, run, seconds


class CollectionController(Node):
    def __init__(self):
        super().__init__('collection_controller')
        self.enabled = self.declare_parameter('enabled', False).value
        # World pose of the odom origin, measured relative to the red camp.
        self.origin = self.declare_parameter('field_from_odom', [0., 0., 0.]).value
        self.plan = Collection()
        self.plan.manual_confirmation = self.declare_parameter('manual_confirmation', True).value
        self.confirm_pressed = False
        self.inputs = {}
        self.start = self.pressed = self.permit = False
        self.outputs = {key: self.create_publisher(kind, '/collection/'+key, 1)
                        for key, kind in [('cmd_vel', Twist), ('supply', Float64),
                                          ('arm_command', JointState),
                                          ('reach', Float64), ('vacuum', Bool),
                                          ('status', String), ('active', Bool)]}
        for topic, kind in [('/odom', Odometry), ('/ball/estimate', BallEstimate),
                            ('/collection/joints', JointState), ('/collection/vacuum_state', String)]:
            self.create_subscription(kind, topic,
                                     lambda msg, key=topic: self.inputs.update({key: (monotonic(), msg)}),
                                     LATEST)
        self.create_subscription(Joy, '/joy', self.joy, LATEST)
        self.create_timer(.05, self.tick)

    def joy(self, msg):
        self.joy_at = monotonic()
        valid = len(msg.buttons) > 9 and len(msg.axes) >= 3
        pressed = valid and bool(msg.buttons[3])
        self.permit = (valid and bool(msg.buttons[9]) and not msg.buttons[1]
                       and all(abs(v) <= .12 for v in msg.axes[:3]))
        if not self.permit:
            self.start = False
            if self.plan.busy:
                self.plan.cancel('STOP')
        elif pressed and not self.pressed and not self.plan.busy:
            self.start = True
        self.pressed = pressed
        confirm = valid and bool(msg.buttons[0])
        p = self.plan
        if (p.manual_confirmation and p.busy and self.permit and confirm
                and not self.confirm_pressed and monotonic()-p.since > .5):
            if p.stage == 'SUCTION' and p.vacuum_cmd:
                p.state = 'holding'
            elif p.stage == 'DROP' and not p.vacuum_cmd:
                p.state = 'delivered'
        self.confirm_pressed = confirm

    def recent(self, key):
        at, msg = self.inputs.get(key, (0., None))
        if msg is None or monotonic()-at > .3:
            return None
        if hasattr(msg, 'header'):
            age = self.get_clock().now().nanoseconds*1e-9 - seconds(msg.header.stamp)
            if not -.02 <= age <= .3:
                return None
        return msg

    def update(self, start):
        p = self.plan
        od, joints, feedback = map(self.recent, ['/odom', '/collection/joints', '/collection/vacuum_state'])
        if not od or not joints or (not p.manual_confirmation and not feedback):
            return p.cancel('STALE')
        q, pos = od.pose.pose.orientation, od.pose.pose.position
        p.joints = dict(zip(joints.name, joints.position))
        if not p.manual_confirmation:
            p.state = feedback.data
        elif start:
            p.state = 'empty'
        if (od.header.frame_id != 'odom' or od.child_frame_id != 'base_link'
                or len(self.origin) != 3 or not .98 <= hypot(q.z, q.w) <= 1.02
                or not all(isfinite(v) for v in [pos.x, pos.y, *self.origin,
                            p.joints.get('supply', float('nan')), p.joints.get('reach', float('nan'))])
                or p.state not in ('empty', 'holding', 'delivered')):
            return p.cancel('INVALID_FEEDBACK')
        ox, oy, a = self.origin
        x = ox + pos.x*cos(a) - pos.y*sin(a)
        y = oy + pos.x*sin(a) + pos.y*cos(a)
        yaw = a + 2*atan2(q.z, q.w)
        p.pose = x, y, yaw
        if start:
            est = self.recent('/ball/estimate')
            if (not est or not est.valid or est.tracking or est.header.frame_id != 'base_link'
                    or abs(seconds(est.header.stamp)-seconds(od.header.stamp)) > .15
                    or not -2.1 <= est.center.x < 0 or not abs(est.center.y) <= 2.1
                    or p.state != 'empty'):
                return p.cancel('NO_TARGET_OR_NOT_EMPTY')
            u, v = est.center.x, est.center.y
            p.request(x+u*cos(yaw)-v*sin(yaw), y+u*sin(yaw)+v*cos(yaw))
        if p.busy:
            return p.tick()

    def tick(self):
        p, out = self.plan, self.outputs
        start, self.start = self.start, False
        cmd = Twist()
        if not self.enabled:
            p.cancel('DISABLED')
        elif not self.permit or monotonic()-self.joy_at > .15:
            if p.busy:
                p.cancel('STOP')
        elif start or p.busy:
            speed = self.update(start)
            if p.busy:
                cmd.linear.x, cmd.linear.y, cmd.angular.z = speed
                out['supply'].publish(Float64(data=p.height))
                out['reach'].publish(Float64(data=p.reach))
                out['vacuum'].publish(Bool(data=p.vacuum_cmd))
        # One timestamped snapshot prevents combining goals from different ticks.
        arm = JointState(name=['supply', 'reach', 'vacuum'])
        arm.header.stamp = self.get_clock().now().to_msg()
        if p.busy:
            arm.position = [p.height, p.reach, float(p.vacuum_cmd)]
        out['arm_command'].publish(arm)
        out['cmd_vel'].publish(cmd)
        out['active'].publish(Bool(data=p.busy))
        status = p.stage
        if p.manual_confirmation and p.stage in ('SUCTION', 'DROP'):
            status += ' 確認後にボタン0を押す'
        out['status'].publish(String(data=status))

    def destroy_node(self):
        self.outputs['cmd_vel'].publish(Twist())
        self.outputs['active'].publish(Bool(data=False))
        super().destroy_node()


def main():
    run(CollectionController)
