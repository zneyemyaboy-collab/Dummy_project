"""独立的 ROS 2 Humble 进程。仅接受规划请求，标准输入结束时退出。"""
import hashlib
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Vector3, Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import FollowJointTrajectory

NAMES = ["j1","j2","j3","j4","j5","j6"]
DOMAIN = "83"


def emit(**message):
    print("DSX " + json.dumps(message, allow_nan=False, separators=(",",":")),flush=True)


def model_hash(package, relative):
    path=Path(get_package_share_directory(package))/relative
    return hashlib.sha256(path.read_bytes().replace(b"\r\n",b"\n")).hexdigest()


def collision_box(name,center,size):
    obj=CollisionObject()
    obj.id=name
    obj.header.frame_id="base"
    obj.operation=CollisionObject.ADD
    shape=SolidPrimitive()
    shape.type=SolidPrimitive.BOX
    shape.dimensions=[float(v)/1000. for v in size]
    at=Pose()
    at.position.x,at.position.y,at.position.z=[float(v)/1000. for v in center]
    at.orientation.w=1.
    obj.primitives=[shape]
    obj.primitive_poses=[at]
    return obj


def plan_segment(node,client,start,goal,obstacles,speed):
    msg=MoveGroup.Goal()
    options=msg.planning_options
    options.plan_only=True
    scene=options.planning_scene_diff
    scene.is_diff=True
    scene.robot_state.is_diff=True
    # 机械臂底座占据桌板中央的安装孔，局部检查另外检查整个 z=0 平面。
    for i,(center,size) in enumerate([
        ((540,0,-26),(920,2000,52)),((-540,0,-26),(920,2000,52)),
        ((0,534,-26),(160,932,52)),((0,-534,-26),(160,932,52))
    ]):
        scene.world.collision_objects.append(collision_box(f"dsx_table_{i}",center,size))
    for i,box in enumerate(obstacles):
        scene.world.collision_objects.append(collision_box(f"dsx_box_{i}",box["center"],box["size"]))
    req=msg.request
    req.group_name="dummy_arm"
    req.start_state.is_diff=False
    req.start_state.joint_state.name=NAMES
    req.start_state.joint_state.position=list(map(math.radians,start))
    req.workspace_parameters.header.frame_id="world"
    req.workspace_parameters.min_corner=Vector3(x=-1.,y=-1.,z=-1.)
    req.workspace_parameters.max_corner=Vector3(x=1.,y=1.,z=1.)
    req.allowed_planning_time=4.
    req.num_planning_attempts=3
    req.max_velocity_scaling_factor=min(1.,speed/20.)
    req.max_acceleration_scaling_factor=min(1.,speed/20.)
    c=Constraints()
    for name,angle in zip(NAMES,goal):
        c.joint_constraints.append(JointConstraint(joint_name=name,position=math.radians(angle),
                                   tolerance_above=.0001,tolerance_below=.0001,weight=1.))
    req.goal_constraints=[c]
    def wait(future,timeout):
        rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
        if not future.done():
            raise TimeoutError("MoveIt 规划服务响应超时")
        return future.result()
    handle=wait(client.send_goal_async(msg),5.)
    if not handle.accepted:
        raise ValueError("MoveIt 拒绝了规划请求")
    response=wait(handle.get_result_async(),14.).result
    if response.error_code.val != 1:
        raise ValueError(f"MoveIt 未找到可用路径，错误码 {response.error_code.val}。请检查起点、目标和场景")
    tr=response.planned_trajectory.joint_trajectory
    if sorted(tr.joint_names)!=NAMES or not 1<len(tr.points)<=8000:
        raise ValueError("MoveIt 返回的关节名称或轨迹长度无效")
    idx=[tr.joint_names.index(name) for name in NAMES]
    rows=[]
    for p in tr.points:
        t=p.time_from_start.sec+p.time_from_start.nanosec*1.e-9
        if len(p.positions)!=6 or not all(math.isfinite(a) for a in p.positions):
            raise ValueError("MoveIt 返回了无效角度")
        rows.append([t,*[math.degrees(p.positions[i]) for i in idx],25.])
    return rows


def run_plan(node,client,data):
    points=data["points"]
    if data.get("engine")!="moveit" or not 2<=len(points)<=48 or not 1<=data["speed"]<=20:
        raise ValueError("无效的规划请求")
    for pt in points:
        if pt["gap"]!=25. or len(pt["q"])!=6 or not all(math.isfinite(v) for v in pt["q"]):
            raise ValueError("MoveIt 模型的夹爪开口固定为 25 mm")
    rows=[]
    marks=[0.]
    for i,(a,b) in enumerate(zip(points,points[1:])):
        start=rows[-1][1:7] if rows else a["q"]
        if max(abs(x-y) for x,y in zip(start,b["q"]))<.01:
            result=[[0.,*start,25.],[.25,*start,25.]]
        else:
            result=plan_segment(node,client,start,b["q"],data["boxes"],data["speed"])
        if max(abs(x-y) for x,y in zip(result[0][1:7],start))>.025:
            raise ValueError(f"第 {i+1} 段起点不一致")
        if max(abs(x-y) for x,y in zip(result[-1][1:7],b["q"]))>.025:
            raise ValueError(f"第 {i+1} 段终点不一致")
        for row in result[1 if i else 0:]:
            rows.append([row[0]+marks[-1],*row[1:]])
        marks.append(rows[-1][0])
        if len(rows)>16000:
            raise ValueError("返回的轨迹过长，请分段规划")
    return dict(rows=rows,marks=marks,source="moveit")


def main():
    if os.environ.get("ROS_LOCALHOST_ONLY")!="1" or os.environ.get("ROS_DOMAIN_ID")!=DOMAIN:
        raise RuntimeError("必须使用 Studio 独立的本机 ROS 域")
    urdf=model_hash("dummy_description","urdf/dummy_v2b_k230.urdf")
    srdf=model_hash("dummy_moveit_config","config/dummy_v2_k230.srdf")
    rclpy.init(args=[])
    node=Node("dummy_studio_x_planning")
    client=ActionClient(node,MoveGroup,"/move_action")
    controller=ActionClient(node,FollowJointTrajectory,"/dummy_arm_controller/follow_joint_trajectory")
    proc=None
    log=tempfile.TemporaryFile()
    try:
        if controller.wait_for_server(timeout_sec=.7) or client.wait_for_server(timeout_sec=.6):
            raise RuntimeError("ROS 域已被其他实例占用，请先关闭之前的规划服务")
        proc=subprocess.Popen(["ros2","launch","dummy_moveit_config","demo.launch.py",
                                "fake_joints:=true","rviz:=false","board:=false",
                                "allow_motion:=false","allow_gripper:=false"],
                               stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+94.
        while not client.wait_for_server(timeout_sec=.5):
            if proc.poll() is not None or time.monotonic()>deadline:
                log.seek(0)
                tail=log.read()[-1100:].decode("utf8",errors="replace")
                print(tail,file=sys.stderr,flush=True)
                raise RuntimeError("move_group 启动失败，请检查 Ubuntu 工作区")
        if controller.wait_for_server(timeout_sec=.4):
            raise RuntimeError("发现真机轨迹接口，已中止")
        emit(ready=True,urdf=urdf,srdf=srdf,domain=DOMAIN)
        for line in sys.stdin:
            try:
                data=json.loads(line)
                if data.get("op")=="close":
                    break
                if proc.poll() is not None or controller.server_is_ready():
                    raise RuntimeError("规划进程已退出或发现实机接口")
                if data.get("op")!="plan":
                    raise ValueError("只允许规划")
                emit(result=run_plan(node,client,data))
            except Exception as e:
                emit(error=str(e)[:480])
    finally:
        if proc is not None and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGTERM)
                proc.wait(timeout=6)
        log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=="__main__":
    try:
        main()
    except Exception as e:
        emit(error=str(e)[:400])
        raise
