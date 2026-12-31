"""Run a real, isolated ROS 2 graph. No hardware nodes in offline modes."""
import math
import os
import signal
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String


@contextmanager
def launch(name, args):
    with open(name+".log","w") as f:
        proc=subprocess.Popen(["ros2","launch"]+args,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=18)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    proc.wait(timeout=8)


def collect(mode):
    from dummy_driver.observation import recordings
    from ament_index_python.packages import get_package_share_directory
    topic="/dummy_replay" if mode=="replay" else "/dummy_observe"
    batch=[]
    tf=[]
    states=[]
    n.create_subscription(JointState,topic+"/joint_states",batch.append,500)
    n.create_subscription(TFMessage,topic+"/tf",tf.append,500)
    n.create_subscription(String,topic+"/status",lambda m:states.append(m.data),500)
    end=time.monotonic()+55
    while time.monotonic()<end:
        rclpy.spin_once(n, timeout_sec=.25)
        if mode=="replay" and len(batch)>=193 and len(states)>=193 and tf:
            break
        if mode=="live" and len(batch)>=100:
            break
    print("mode",mode,"received",len(batch),"status",len(states),"tf",len(tf),flush=True)
    assert batch, "no frames"
    print("first",list(batch[0].position),"last",list(batch[-1].position))
    if mode=="replay":
        q=list(recordings(Path(get_package_share_directory("dummy_driver"))/"data"/"rest_record.json"))
        assert len(batch)==len(q)==193 and tf
        assert all(max(abs(a-math.radians(b)) for a,b in zip(m.position,v["raw_deg"]))<1e-7 for m,(_,v) in zip(batch,q))
    else:
        assert len(batch)>=100 and states
        print("live status sample",states[-1])
    assert all(m.name==["j1","j2","j3","j4","j5","j6"] and len(m.position)==6 for m in batch)
    if mode=='live' and os.environ.get("CHECK_TF")=='1':
        assert tf, 'no live TF'
    assert n.count_publishers("/joint_states")==0
    print("OBSERVE_OK",flush=True)


def plan():
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints,JointConstraint
    from geometry_msgs.msg import Vector3
    from rclpy.action import ActionClient
    from control_msgs.action import FollowJointTrajectory
    n.create_subscription(JointState,"/joint_states",lambda m:None,10)
    client=ActionClient(n,MoveGroup,"/move_action")
    assert client.wait_for_server(timeout_sec=60.),'no move_group'
    assert not ActionClient(n,FollowJointTrajectory,"/dummy_arm_controller/follow_joint_trajectory").wait_for_server(timeout_sec=1.)
    g=MoveGroup.Goal()
    r=g.request
    r.group_name="dummy_arm"
    r.num_planning_attempts=3
    r.allowed_planning_time=6.
    r.max_velocity_scaling_factor=.25
    r.max_acceleration_scaling_factor=.25
    r.start_state.is_diff=True
    r.workspace_parameters.header.frame_id="world"
    r.workspace_parameters.min_corner=Vector3(x=-1.,y=-1.,z=-1.)
    r.workspace_parameters.max_corner=Vector3(x=1.,y=1.,z=1.)
    c=Constraints()
    for i,x in enumerate([.2,.1,1.7,.2,.1,0.]):
        c.joint_constraints.append(JointConstraint(joint_name="j%d"%(i+1),
            position=x,tolerance_above=.01,tolerance_below=.01,weight=1.))
    r.goal_constraints.append(c)
    g.planning_options.plan_only=True
    def wait(f):
        rclpy.spin_until_future_complete(n,f,timeout_sec=35.)
        assert f.done()
        return f.result()
    h=wait(client.send_goal_async(g))
    assert h.accepted
    res=wait(h.get_result_async()).result
    tr=res.planned_trajectory.joint_trajectory
    print("planning code",res.error_code.val,"points",len(tr.points),tr.joint_names)
    assert res.error_code.val==1 and len(tr.points)>1
    print("PLAN_ONLY_OK",flush=True)


mode=sys.argv[1]
assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID']=='72'
rclpy.init(args=[])
n=Node("migration_probe")
try:
    if mode=="replay":
        with launch(mode,["dummy_driver","replay.launch.py","rviz:=false"]):
            collect(mode)
            time.sleep(1.)
    elif mode=="live":
        collect(mode)
    elif mode=="plan":
        with launch(mode,["dummy_moveit_config","demo.launch.py","fake_joints:=true","rviz:=false"]):
            plan()
        trace = Path('plan.log').read_text()
        assert 'Segmentation fault' not in trace and 'process has died' not in trace
        assert any('move_group' in line and 'finished cleanly' in line for line in trace.splitlines())
        print('PLAN_SHUTDOWN_OK')
finally:
    n.destroy_node()
    if rclpy.ok():rclpy.shutdown()
