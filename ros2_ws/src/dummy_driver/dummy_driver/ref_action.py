"""ROS 2 FollowJointTrajectory server for a single supervised REF session.

Standard I/O carries a normalized goal and per-sample feedback, never USB
packets. A local supervisor owns both the USB handle and the decision to move.
"""
import argparse
import json
import math
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory as Action

from .checks import NAMES, REST, six, tolerances
from .ref_motion import Plan, VMAX, AMAX

CHANNELS = {"simulate":"dummy_ref_sim", "preview":"dummy_ref_preview",
            "live":"dummy_arm_controller"}


def send(**msg):
    print(json.dumps(msg, allow_nan=False, separators=(',',':')),flush=True)


def receive():
    line=sys.stdin.readline(300000)
    if not line.endswith("\n"):
        raise IOError("主机通道中断或超长")
    return json.loads(line)


def seconds(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 10**9:
        raise ValueError("轨迹时间无效")
    return stamp.sec+stamp.nanosec*1e-9


def normalize(goal):
    tr=goal.trajectory
    if len(tr.joint_names)!=6 or set(tr.joint_names)!=set(NAMES):
        raise ValueError("必须且只能指定六个关节")
    if (seconds(tr.header.stamp) or goal.multi_dof_trajectory.points or
            goal.component_path_tolerance or goal.component_goal_tolerance):
        raise ValueError("不支持预约、多自由度或分量容差")
    if len(tr.points)>1000:
        raise ValueError("点数超限")
    order=[tr.joint_names.index(j) for j in NAMES]
    t,q=[],[]
    for p in tr.points:
        if len(p.effort):
            raise ValueError("不支持力矩指令")
        for values,cap in ((p.velocities,VMAX),(p.accelerations,AMAX)):
            if len(values) and max(abs(math.degrees(z)) for z in six(values))>cap+1e-6:
                raise ValueError("超出当前速度或加速度限制")
        t.append(seconds(p.time_from_start))
        values=six(p.positions)
        q.append([round(math.degrees(values[i]),6) for i in order])
    return Plan.from_dict(dict(names=list(NAMES),seconds=t,degrees=q,
        path_deg=tolerances(goal.path_tolerance,2.),
        goal_deg=tolerances(goal.goal_tolerance,.25),
        settle_s=seconds(goal.goal_time_tolerance) or 2.))


class Bridge(Node):
    def __init__(self, mode, *, stall=False):
        super().__init__("dummy_ref_direct_"+mode)
        self.mode=mode
        self.inject_stall=stall and mode=="simulate"
        self.action="/"+CHANNELS[mode]+"/follow_joint_trajectory"
        self.group=ReentrantCallbackGroup()
        self.lock=threading.Lock()
        self.finished=threading.Event()
        self.accepted=threading.Event()
        self.states=self.create_publisher(JointState,
            "/"+CHANNELS[mode]+"/joint_states",10)
        self.server=ActionServer(self,Action,self.action,
            goal_callback=self.check,cancel_callback=lambda _:CancelResponse.ACCEPT,
            execute_callback=self.execute,callback_group=self.group)

    def check(self,request):
        try:
            normalize(request)
        except (TypeError,ValueError,OverflowError) as exc:
            print("拒绝轨迹",str(exc),file=sys.stderr,flush=True)
            return GoalResponse.REJECT
        if not self.lock.acquire(False):
            return GoalResponse.REJECT
        self.accepted.set()
        return GoalResponse.ACCEPT

    def _feedback_listeners(self):
        return {bytes(item.endpoint_gid) for item in
                self.get_subscriptions_info_by_topic(self.action+"/_action/feedback")}

    def execute(self,handle):
        result=Action.Result()
        result.error_code=Action.Result.INVALID_GOAL
        try:
            if handle.is_cancel_requested:
                send(kind="cancel_before_start")
                handle.canceled()
                return result
            peers=self._feedback_listeners()
            if self.mode=="live" and len(peers)!=1:
                send(kind="cancel_before_start")
                raise RuntimeError("实机会话需要唯一的动作反馈订阅端")
            send(kind="goal",plan=normalize(handle.request).as_dict())
            expected=0
            while True:
                msg=receive()
                if msg["kind"]=="result":
                    break
                if msg["kind"]!="feedback" or msg["index"]!=expected:
                    raise ValueError("主机反馈顺序有误")
                lost=self.mode=="live" and self._feedback_listeners()!=peers
                if not handle.is_cancel_requested and not lost:
                    self.report(handle,msg)
                if self.inject_stall and expected==5:
                    time.sleep(.175)
                send(kind="cancel" if handle.is_cancel_requested or lost else "next",index=expected)
                expected+=1
            state=msg["status"]
            result.error_string=msg.get("detail","")
            if state=="ok" and expected>1 and self.mode!="preview":
                if handle.is_cancel_requested:
                    handle.canceled()
                else:
                    result.error_code=Action.Result.SUCCESSFUL
                    handle.succeed()
            elif state=="cancel" and handle.is_cancel_requested:
                result.error_string="取消已确认，流式控制已退出"
                handle.canceled()
            else:
                result.error_code={"deadline":Action.Result.GOAL_TOLERANCE_VIOLATED,
                    "fault":Action.Result.PATH_TOLERANCE_VIOLATED}.get(state,Action.Result.INVALID_GOAL)
                handle.abort()
            return result
        except Exception as exc:
            result.error_string="主机未确认执行结束："+str(exc)
            if handle.is_active:
                handle.abort()
            return result
        finally:
            self.finished.set()

    def report(self,handle,msg):
        fb=Action.Feedback()
        fb.header.stamp=self.get_clock().now().to_msg()
        fb.joint_names=list(NAMES)
        fb.desired.positions=list(map(math.radians,six(msg["target"])))
        fb.actual.positions=list(map(math.radians,six(msg["actual"])))
        fb.error.positions=[d-a for d,a in zip(fb.desired.positions,fb.actual.positions)]
        ns=round(msg["elapsed"]*1e9)
        for p in (fb.desired,fb.actual,fb.error):
            p.time_from_start.sec,p.time_from_start.nanosec=divmod(ns,10**9)
        state=JointState()
        state.header=fb.header
        state.name=list(NAMES)
        state.position=fb.actual.positions
        self.states.publish(state)
        handle.publish_feedback(fb)


def demo_goal(source="success"):
    """Only used by isolated simulation. The controlled joint is last on purpose."""
    goal=Action.Goal()
    if source=="moveit":
        from pathlib import Path
        plan=Plan.from_dict(json.loads(Path("native_motion.json").read_text(encoding="utf8")))
        goal.trajectory.joint_names=list(NAMES)
        for t,q in zip(plan.times,plan.positions):
            point=JointTrajectoryPoint()
            point.positions=list(map(math.radians,q))
            point.time_from_start.sec,point.time_from_start.nanosec=divmod(round(t*1e9),10**9)
            goal.trajectory.points.append(point)
        return goal
    goal.trajectory.joint_names=list(reversed(NAMES))
    for i in range(21):
        p=JointTrajectoryPoint()
        p.positions=list(map(math.radians,reversed([.5*(1-math.cos(math.pi*i/20)),*REST[1:]])))
        p.time_from_start.sec,p.time_from_start.nanosec=divmod(i*50000000,10**9)
        goal.trajectory.points.append(p)
    return goal


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode",choices=list(CHANNELS),required=True)
    ap.add_argument("--demo",choices=["success","cancel","moveit","stall"])
    args=ap.parse_args()
    if args.demo and args.mode!="simulate":
        ap.error("内置测试只用于隔离模拟")
    rclpy.init(args=[])
    node=Bridge(args.mode,stall=args.demo=="stall")
    pool=MultiThreadedExecutor(num_threads=4)
    pool.add_node(node)
    send(kind="ready",mode=args.mode,action=node.action)
    try:
        if args.demo:
            client=ActionClient(node,Action,node.action,callback_group=node.group)
            frames=[]
            if not client.wait_for_server(timeout_sec=7.):
                raise RuntimeError("模拟 action 未发现")
            def on_feedback(msg):
                fb=msg.feedback
                frames.append(max(map(abs,fb.error.positions)))
            f=client.send_goal_async(demo_goal(args.demo),feedback_callback=on_feedback)
            deadline=time.monotonic()+15.
            while not f.done() and time.monotonic()<deadline:
                pool.spin_once(timeout_sec=.01)
            handle=f.result()
            if not handle or not handle.accepted:
                raise RuntimeError("模拟轨迹未被接收")
            result=handle.get_result_async()
            cancel=False
            while not result.done() and time.monotonic()<deadline:
                if args.demo=="cancel" and len(frames)>=5 and not cancel:
                    handle.cancel_goal_async()
                    cancel=True
                pool.spin_once(timeout_sec=.005)
            if not result.done():
                raise RuntimeError("等待模拟 action 超时")
            r=result.result()
            send(kind="verified",status=r.status,code=r.result.error_code,
                 detail=r.result.error_string,feedback=len(frames),
                 max_error_deg=math.degrees(max(frames,default=0.)))
        else:
            for event,timeout in ((node.accepted,90),(node.finished,40)):
                deadline=time.monotonic()+timeout
                while not event.is_set():
                    if time.monotonic()>deadline:
                        raise RuntimeError("一次性会话已过期")
                    pool.spin_once(timeout_sec=.02)
            deadline=time.monotonic()+.6
            while time.monotonic()<deadline:
                pool.spin_once(timeout_sec=.02)
    finally:
        pool.shutdown(timeout_sec=2.)
        if args.demo and "client" in locals():
            client.destroy()
        node.server.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=="__main__":
    main()
