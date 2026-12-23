"""Offline, with synthetic counts only. Pass the Newreal directory as argv[1]."""
import json
import sys
from tempfile import NamedTemporaryFile
from time import monotonic
from unittest.mock import Mock

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy, JointState
from ball_auto_approach.rack_bridge import RackBridge
from ball_auto_approach.rack_axis import Axis

sys.path.insert(0, sys.argv[1])
from pump_rack_node import decode_feedback, speed_frame, duty_frame

axis = Axis((1<<24)-100, 100, .5, 1, 5)
assert axis.position(0) == .25
rclpy.init(args=[])
node = Node('offline_rack_test')
try:
    with NamedTemporaryFile(mode='w') as f:
        params = dict(zero=0, end=50000, stroke=.5, direction=1, speed=5)
        json.dump(dict(supply=dict(params, stroke=.420, end=42000),
                       reach=dict(params, stroke=.335, end=33500)), f)
        f.flush()
        b = RackBridge(node, f.name)
    b.pub = Mock()
    def feed(z, h):
        for cid, raw in [(0x322,z),(0x323,h),(0x324,0)]:
            b.feedback(decode_feedback(cid,8,bytes(5)+raw.to_bytes(3,'big')),monotonic())
    def send(values):
        msg = JointState(name=['supply','reach','vacuum'],position=values)
        msg.header.stamp = node.get_clock().now().to_msg()
        b.command(msg)
        return b.tick(monotonic())
    joy = Joy(axes=[0.]*3,buttons=[0]*15)
    joy.buttons[9] = 1
    b.joy(joy, True)
    feed(0, 0)
    off = False, (0,0)
    assert send([.415,0.,0.]) == off
    send([])
    pump, speeds = send([.415,0.,1.])
    assert duty_frame(4,pump) == (0x221,bytes.fromhex('7fff'))
    assert speed_frame(*speeds) == (0x218,bytes.fromhex('0000000000050000'))
    feed(41500,0)
    assert send([.415,.280623,1.]) == (True,(0,5))
    assert abs(b.pub.publish.call_args.args[0].position[0]-.415) < 1e-6
    feed(41500,28062)
    assert send([.415,.280623,0.]) == off
    assert send([0.,0.,0.]) == (False,(0,-5))
    b.joy(joy,False)
    assert b.tick(monotonic()) == off
    b.joy(joy,True)
    send([])
    send([.415,0.,0.])
    b.feedback(decode_feedback(0x322,3,bytes.fromhex('370000')),monotonic())
    assert b.fault and b.tick(monotonic()) == off
    print('CAN encoding, position, sequencing, Joy stop and E-stop test OK')
finally:
    node.destroy_node()
    rclpy.shutdown()
