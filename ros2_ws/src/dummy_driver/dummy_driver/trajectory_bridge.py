"""ROS 2 六轴轨迹桥。默认仅模拟，不解锁或使能，实机必须已获得现场授权。"""
import ast
import math
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .board import BoardError, BoardLink, read_frame, read_joint_angles
from .checks import NAMES, in_range, six, tolerances, validate_points, within

Result = FollowJointTrajectory.Result
SETUP = ("import dummy_controller as _dc, dummy_stream as _ds\n"
         "_TRJ = _ds.StreamSession(_dc.robot(), %(timeout)d, %(vel).6f, %(acc).6f)")
TEARDOWN = "_TRJ.end(3000)"


class _Trajectory:
    def __init__(self, goal):
        tr = goal.trajectory
        if len(tr.joint_names) != 6 or set(tr.joint_names) != set(NAMES):
            raise ValueError("需完整且唯一的 j1～j6")
        if tr.header.stamp.sec or tr.header.stamp.nanosec:
            raise ValueError("桥只支持立即开始的轨迹")
        order = [tr.joint_names.index(n) for n in NAMES]
        self.positions, self.times = [], []
        for p in tr.points:
            if not 0 <= p.time_from_start.nanosec < 10**9:
                raise ValueError("纳秒字段越界")
            t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            if t < 0 or (self.times and t <= self.times[-1]):
                raise ValueError("轨迹时间必须严格递增")
            self.times.append(t)
            values = six(p.positions)
            q = six([math.degrees(values[i]) for i in order])
            if not in_range(q):
                raise ValueError("目标超过固件关节限位")
            self.positions.append(q)
        if not self.times:
            raise ValueError("空轨迹")
        self.duration = self.times[-1]
        self.goal = tolerances(goal.goal_tolerance, 0.5)
        self.path = tolerances(goal.path_tolerance, 4.)
        gt = goal.goal_time_tolerance
        self.settle = (gt.sec + gt.nanosec * 1e-9) or 2.
        if not 0 < self.settle <= 10:
            raise ValueError("到位等待时间无效")

    def at(self, when):
        if when <= self.times[0]:
            return self.positions[0]
        for i,t in enumerate(self.times[1:],1):
            if when <= t:
                f = (when-self.times[i-1])/(t-self.times[i-1])
                return tuple(a+(b-a)*f for a,b in zip(self.positions[i-1],self.positions[i]))
        return self.positions[-1]


class Cancelled(Exception):
    pass


class TrajectoryBridge(Node):
    def __init__(self):
        super().__init__("dummy_trajectory_bridge")
        def param(key, default):
            return self.declare_parameter(key,default).value
        port = param("port","auto")
        self._control_hz = param("control_hz",12.)
        self._max_vel = param("max_vel_deg_s",20.)
        self._max_acc = param("max_acc_deg_s2",80.)
        self._stream_timeout = param("stream_timeout_ms",300)
        self._start_tolerance = param("start_tolerance_deg",0.5)
        self._dry_run = param("dry_run",True)
        self._allow_motion = param("allow_motion",False)
        self._state_rate = param("state_rate_hz",5.)
        self.with_gripper = param("with_gripper",False)
        if not (0 < self._max_vel <= 20 and 0 < self._max_acc <= 80 and
                5 <= self._control_hz <= 12 and 0 < self._state_rate <= 10 and
                0 < self._start_tolerance <= 1 and
                200 <= self._stream_timeout <= 300 and
                1000/self._control_hz < self._stream_timeout * .7):
            raise ValueError("轨迹参数超过已限定范围")
        if self._dry_run and self.with_gripper:
            raise ValueError("离线轨迹桥不加载硬件夹爪")
        self.link = BoardLink(port)
        self._lock = threading.Lock()
        self._reserved = threading.Lock()
        self._group = ReentrantCallbackGroup()
        self._joint_pub = self.create_publisher(JointState,"joint_states",1)
        if not self._dry_run:
            self._timer = self.create_timer(1/self._state_rate, self._idle_state_tick,
                                             callback_group=self._group)
        # 模拟动作与真机使用不同名称，避免两个服务器响应同一请求。
        action = param("action_name", ("dummy_sim_controller" if self._dry_run else
                                       "dummy_arm_controller")+"/follow_joint_trajectory")
        if self._dry_run or self._allow_motion:
            self._server = ActionServer(self,FollowJointTrajectory,action,
                execute_callback=self.execute,goal_callback=self._on_goal,
                cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=self._group)
        self.get_logger().info("串口=%s，模拟=%s，执行许可=%s" % (port,self._dry_run,self._allow_motion))

    def _on_goal(self, request):
        if not (self._dry_run or self._allow_motion):
            return GoalResponse.REJECT
        try:
            _Trajectory(request)
        except (ValueError,TypeError,OverflowError) as exc:
            self.get_logger().warn(str(exc))
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT if self._reserved.acquire(False) else GoalResponse.REJECT

    def execute(self, handle):
        result = Result()
        try:
            tr = _Trajectory(handle.request)
            if self._dry_run:
                self._dry(handle,tr)
            elif self._allow_motion:
                with self._lock:
                    self._live(handle,tr)
            else:
                raise ValueError("只读模式禁止执行")
            self._check_cancel(handle)
            handle.succeed()
            result.error_code = Result.SUCCESSFUL
            result.error_string = "模拟完成，未访问设备" if self._dry_run else "实测到位，流式已退出"
        except Cancelled:
            handle.canceled()
            result.error_string = "已取消，未发送后续目标"
        except Exception as exc:
            result.error_code = (Result.GOAL_TOLERANCE_VIOLATED if isinstance(exc,GoalTimeout)
                                 else Result.PATH_TOLERANCE_VIOLATED)
            result.error_string = str(exc)
            self.get_logger().error("轨迹中止："+str(exc))
            handle.abort()
        finally:
            self._reserved.release()
        return result

    @staticmethod
    def _check_cancel(handle):
        if handle.is_cancel_requested:
            raise Cancelled()

    def _dry(self,handle,tr):
        start = time.monotonic()
        while True:
            self._check_cancel(handle)
            t = time.monotonic()-start
            self._feedback(handle,tr.at(t),None)
            if t >= tr.duration:
                return
            time.sleep(min(1/self._control_hz,tr.duration-t))

    def _live(self,handle,tr):
        self._check_cancel(handle)
        enabled = self.link.eval(
            "(lambda c:(c.state,c.authorization_status(False),c.dummy_serial_number,"
            "c.protocol.profile,c.protocol.descriptor_verified,c.protocol.static_fallback_active))"
            "(__import__('dummy_controller').get_controller())",timeout=1.)
        if ast.literal_eval(enabled) != ('READY',{'motion_armed':True,'maintenance_armed':False},
                                      54259202667571,'stream_power_rgb',True,False):
            raise BoardError("需要现场运动授权和已校验的主控")
        initial = read_frame(self.link)
        initial.validate(motion=True)
        validate_points(tr.times,tr.positions,initial.q,self._start_tolerance,self._max_vel,self._max_acc)
        self.link.exec_source(SETUP % dict(timeout=self._stream_timeout,vel=self._max_vel,
                                         acc=self._max_acc),timeout=2.)
        self._check_cancel(handle)
        # begin 可能已经生效但应答丢失，不重试或重放。退出未确认时也不能报告成功。
        try:
            prev = read_frame(self.link,"_TRJ.begin()")
            prev.validate(running=True,motion=True)
            validate_points(tr.times,tr.positions,prev.q,self._start_tolerance,self._max_vel,self._max_acc)
            self._stream(handle,tr,prev)
        finally:
            self.link.exec_source(TEARDOWN,timeout=4.)
        end = read_frame(self.link)
        end.validate(motion=True)
        self._check_cancel(handle)
        if not within(tr.positions[-1],end.q,tr.goal):
            raise GoalTimeout("结束后实测关节未到位")

    def _stream(self, handle, tr, prev):
        start = last = time.monotonic()
        period = 1 / self._control_hz
        stable = 0
        while True:
            self._check_cancel(handle)
            now = time.monotonic()
            elapsed = now-start
            if now-last >= self._stream_timeout * .0008:
                raise BoardError("主机调度滞后，停止发送")
            if elapsed > tr.duration+tr.settle:
                raise GoalTimeout("实测末态未连续满足容差")
            last = now
            target = tr.at(elapsed)
            args = ','.join('%.6f'%x for x in target)
            frame = read_frame(self.link,"_TRJ.exchange(("+args+"))")
            frame.validate(prev,running=True,motion=True)
            prev = frame
            self._joint(frame.q)
            self._feedback(handle,target,frame.q)
            if not within(target,frame.q,tr.path):
                raise BoardError("实测跟踪误差超限")
            self._check_cancel(handle)
            if elapsed >= tr.duration:
                done = (frame.flags & 0x7e00) == 0x7e00 and within(target,frame.q,tr.goal)
                stable = stable+1 if done else 0
                if stable >= 3:
                    return
            time.sleep(max(0.,period-(time.monotonic()-now)))

    def _feedback(self, handle, desired, measured):
        fb = FollowJointTrajectory.Feedback()
        fb.header.stamp = self.get_clock().now().to_msg()
        fb.joint_names = list(NAMES)
        fb.desired.positions = list(map(math.radians,desired))
        if measured is not None:
            fb.actual.positions = list(map(math.radians,measured))
            fb.error.positions = [math.radians(x-y) for x,y in zip(desired,measured)]
        handle.publish_feedback(fb)

    def _joint(self, q):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(NAMES)
        msg.position = list(map(math.radians,q))
        self._joint_pub.publish(msg)

    def _idle_state_tick(self):
        if self._dry_run or self._reserved.locked() or not self._lock.acquire(False):
            return
        try:
            q=read_joint_angles(self.link)
            if not in_range(q):
                self.get_logger().warn("实测越限，禁止执行", throttle_duration_sec=5.)
                return
            self._joint(q)
        except (BoardError,ValueError,TimeoutError,OSError) as exc:
            self.link.close()
            self.get_logger().warn("未取得有效反馈："+str(exc),throttle_duration_sec=5.)
        finally:
            self._lock.release()

    def destroy_node(self):
        self.link.close()
        return super().destroy_node()


class GoalTimeout(RuntimeError):
    pass


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryBridge()
    executor = MultiThreadedExecutor(num_threads=3)
    nodes = [node]
    if node.with_gripper:
        from .gripper_node import GripperNode
        nodes.append(GripperNode(link=node.link,lock=node._lock,busy=node._reserved.locked))
    for n in nodes:
        executor.add_node(n)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        for n in reversed(nodes):
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
