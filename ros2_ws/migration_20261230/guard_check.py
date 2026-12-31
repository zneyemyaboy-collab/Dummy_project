"""ROS 2 消息对象 + 虚拟回复。serial.Serial.open 被替换为必失败函数。"""
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch
import math
import rclpy
from std_srvs.srv import Trigger
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from dummy_driver.trajectory_bridge import TrajectoryBridge, _Trajectory, Cancelled, GoalTimeout
from dummy_driver.gripper_node import GripperNode
from dummy_driver.checks import Frame, HOME, NAMES
from dummy_driver.board import BoardError
from dummy_driver.grasp_node import GraspNode


def check_fails(expected, action):
    try:action()
    except expected:return
    raise AssertionError(expected)


def check_bridge():
    msg=FollowJointTrajectory.Goal()
    msg.trajectory.joint_names=list(NAMES)
    pt=JointTrajectoryPoint(positions=[float(math.radians(x)) for x in HOME])
    msg.trajectory.points.append(pt)
    a=_Trajectory(msg)
    h=Mock(is_cancel_requested=False)
    with patch.object(bridge.link,"open",side_effect=AssertionError("hardware access")):
        bridge._dry(h,a)
        bridge._idle_state_tick()
    fb=h.publish_feedback.call_args.args[0]
    assert not fb.actual.positions and len(fb.desired.positions)==6
    actual=(1.,0.,90.,0.,0.,0.)
    bridge._feedback(h, HOME,actual)
    fb=h.publish_feedback.call_args.args[0]
    assert abs(fb.actual.positions[0]-math.pi/180.)<1e-9
    assert abs(fb.error.positions[0]+math.pi/180.)<1e-9
    assert fb.desired.positions[0]==0.
    assert not grip._on_status(None,Trigger.Response()).success
    assert grip._on_close(None,Trigger.Response()).success
    initial=Frame(100,0,3,1,0,5,HOME)
    def response(i,flags=3,q=HOME,age=4):
        return Frame(100+83000*i,i,flags,1,0,age,q)
    def exchange(samples):
        with patch("dummy_driver.trajectory_bridge.read_frame",side_effect=samples):
            bridge._stream(h,a,initial)
    exchange([response(i,32259) for i in range(1,4)])
    for x in (response(1,19),response(1,11),response(1,age=25),response(2)):
        check_fails(ValueError,lambda:exchange([x]))
    h.is_cancel_requested=True
    check_fails(Cancelled,lambda:exchange([]))
    h.is_cancel_requested=False
    a.settle=.12
    check_fails(GoalTimeout,lambda:exchange([response(i,32259,actual) for i in range(1,4)]))
    print('ROS_GUARDS_OK: dry status, no serial, actual/error, cancel, deadline, rejected, clamp, stale, seq gap, stable x3')


rclpy.init(args=[])
with patch("serial.Serial.open",side_effect=AssertionError('serial opening prohibited')):
    bridge=TrajectoryBridge()
    grip=GripperNode()
    grasp=GraspNode()
    try:
        check_bridge()
    finally:
        for node in (grasp,grip,bridge):
            node.destroy_node()
        rclpy.shutdown()
