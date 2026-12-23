"""Run in a private ROS domain after sourcing the workspace."""
from unittest.mock import Mock
from time import monotonic

import rclpy
from ball_auto_approach.collection_controller import (
    CollectionController, Joy, Odometry, JointState, String, BallEstimate)

rclpy.init(args=['--ros-args', '-p', 'enabled:=true'])
node = CollectionController()
try:
    node.outputs = {k: Mock() for k in node.outputs}
    stamp = node.get_clock().now().to_msg()
    od = Odometry()
    od.header.frame_id, od.child_frame_id = 'odom', 'base_link'
    od.header.stamp = stamp
    od.pose.pose.position.x = -2.143
    est = BallEstimate(valid=True)
    est.header.frame_id, est.header.stamp = 'base_link', stamp
    est.center.x, est.center.y = -.5, .2
    joints = JointState(name=['supply', 'reach'], position=[.415, 0.])
    joints.header.stamp = stamp
    for key, msg in [('/odom', od), ('/ball/estimate', est), ('/collection/joints', joints),
                     ('/collection/vacuum_state', String(data='empty'))]:
        node.inputs[key] = monotonic(), msg
    joy = Joy(axes=[0.]*3, buttons=[0]*10)
    joy.buttons[9] = joy.buttons[3] = 1
    node.joy(joy)
    node.tick()
    pub = node.outputs['cmd_vel'].publish
    assert node.plan.busy and pub.call_args.args[0].linear.y > 0
    joy.buttons[9] = 0
    node.joy(joy)
    node.tick()
    assert not node.plan.busy and pub.call_args.args[0].linear.y == 0.
    print('ROS adapter start and deadman release OK')
finally:
    node.destroy_node()
    rclpy.shutdown()
