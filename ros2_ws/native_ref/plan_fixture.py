"""Produce a plan only in an isolated demo scene. The controller test is separate."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints,JointConstraint
from control_msgs.action import FollowJointTrajectory
from dummy_driver.checks import NAMES, REST
from dummy_driver.ref_action import normalize


def plan(node):
    arm=ActionClient(node,FollowJointTrajectory,"/dummy_arm_controller/follow_joint_trajectory")
    if arm.wait_for_server(timeout_sec=1.):
        raise RuntimeError("检测到实机 action，取消离线验证")
    mg=ActionClient(node,MoveGroup,"/move_action")
    if not mg.wait_for_server(timeout_sec=40.):
        raise RuntimeError("move_group 未就绪")
    goal=MoveGroup.Goal()
    goal.planning_options.plan_only=True
    req=goal.request
    req.group_name="dummy_arm"
    req.start_state.is_diff=False
    req.start_state.joint_state.name=list(NAMES)
    req.start_state.joint_state.position=list(map(math.radians,REST))
    req.workspace_parameters.header.frame_id="world"
    req.workspace_parameters.min_corner=Vector3(x=-1.,y=-1.,z=-1.)
    req.workspace_parameters.max_corner=Vector3(x=1.,y=1.,z=1.)
    req.allowed_planning_time=5.
    req.num_planning_attempts=3
    req.max_velocity_scaling_factor=.15
    req.max_acceleration_scaling_factor=.15
    c=Constraints()
    for joint,angle in zip(NAMES,[1.50,-74.,179.,.5,-.5,.5]):
        c.joint_constraints.append(JointConstraint(joint_name=joint,position=math.radians(angle),
                                     tolerance_above=.0001,tolerance_below=.0001,weight=1.))
    req.goal_constraints.append(c)
    def wait(f):
        rclpy.spin_until_future_complete(node,f,timeout_sec=18.)
        if not f.done():raise TimeoutError("MoveIt 规划超时")
        return f.result()
    handle=wait(mg.send_goal_async(goal))
    if not handle.accepted:raise RuntimeError("MoveIt 未接收")
    res=wait(handle.get_result_async()).result
    if res.error_code.val!=1:
        raise RuntimeError(f"MoveIt 返回 {res.error_code.val}")
    tr=res.planned_trajectory.joint_trajectory
    print("MoveIt plan_only points",len(tr.points),"names",tr.joint_names)
    print("start and end (deg)",*[list(map(math.degrees,p.positions)) for p in [tr.points[0],tr.points[-1]]])
    # Keep positions and timing intact. Do not inject velocities into the controller.
    f=FollowJointTrajectory.Goal()
    f.trajectory=tr
    f.trajectory.header.stamp.sec=f.trajectory.header.stamp.nanosec=0
    plan=normalize(f)
    return plan.as_dict()


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='72':
        raise RuntimeError("请使用本机独立的测试域 72")
    rclpy.init(args=[])
    node=Node("ref_plan_offline")
    with open("direct-plan.log","w") as out:
        proc=subprocess.Popen(["ros2","launch","dummy_moveit_config","demo.launch.py",
                               "fake_joints:=true","rviz:=false","allow_motion:=false"],
                              stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            result=plan(node)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    proc.wait(timeout=8)
            node.destroy_node()
            rclpy.shutdown()
    log=Path("direct-plan.log").read_text()
    if "process has died" in log or "Segmentation fault" in log:
        raise RuntimeError("MoveIt 未正常退出")
    Path("native_motion.json").write_text(json.dumps(result,indent=2))
    print("MOVEIT_PLAN_OK",result["seconds"][-1])


if __name__=="__main__":
    main()
