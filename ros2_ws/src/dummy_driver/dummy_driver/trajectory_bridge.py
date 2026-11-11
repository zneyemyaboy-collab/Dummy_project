"""FollowJointTrajectory → K230 流式接口（方案 A：PC 侧循环喂目标）。

为什么不用 ``move_j`` 点位：板上固件是 stream 版（`protocol.profile == "stream"`），
流式接口由主控 200 Hz 外推、自己限速限加速度、300 ms 收不到指令就减速停下；用
点位 ``move_j`` 执行 MoveIt 的几十个航点会变成「走一步停一下」，而且每次调用都
阻塞到到位。

本节点每个控制周期（默认 12 Hz，实测一次 REPL 往返约 70 ms）经 REPL 调一次 ``StreamSession.exchange``，把
插值后的目标角（度，与 move_j 同坐标）送给板端。注意：

* 目标必须落在固件 ``JOINT_LIMITS_DEG`` 内，否则板端 ``exchange`` 直接抛错；
  这里统一夹到「限位 ± limits_margin_deg」。
* 主控拒收比自己内部参考超前 5° 的目标；正常轨迹每周期只走零点几度，不会触发。
* ``dry_run``（默认 true）只走时间轴和反馈，不下发任何指令；真动臂要同时给
  ``allow_motion:=true`` 和 ``dry_run:=false``。
"""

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

from .board import BoardError, BoardLink, read_joint_angles

JOINT_NAMES = ("j1", "j2", "j3", "j4", "j5", "j6")
# 与 canmv/dummy_interface.py 的 JOINT_LIMITS_DEG 一致（固件坐标，度）
JOINT_LIMITS_DEG = (
    (-170.0, 170.0),
    (-75.0, 90.0),
    (35.0, 180.0),
    (-180.0, 180.0),
    (-120.0, 120.0),
    (-720.0, 720.0),
)

PREPARE_SOURCE = (
    "import dummy_controller as _dc, dummy_stream as _ds\n"
    "_dc.arm_motion('I_UNDERSTAND_MOTION')\n"
    "_dc.robot_enable(True)"
)
SETUP_SOURCE = (
    "import dummy_stream as _ds\n"
    "_TRJ = _ds.StreamSession(_dc.robot(), %(timeout)d, %(vel).1f, %(acc).1f)\n"
    "_TRJ.begin()"
)
TEARDOWN_SOURCE = "_TRJ.end(3000)"


class _Trajectory:
    """把 action 里的轨迹点整理成「时间 → 六轴目标角（度）」。"""

    def __init__(self, joint_trajectory):
        index = {name: i for i, name in enumerate(joint_trajectory.joint_names)}
        missing = [name for name in JOINT_NAMES if name not in index]
        if missing:
            raise ValueError("轨迹缺少关节 %s" % ",".join(missing))

        times = []
        positions = []
        for point in joint_trajectory.points:
            times.append(point.time_from_start.sec +
                         point.time_from_start.nanosec * 1e-9)
            positions.append([
                math.degrees(point.positions[index[name]]) for name in JOINT_NAMES])
        if not times:
            raise ValueError("轨迹没有任何点")
        if any(b < a for a, b in zip(times, times[1:])):
            raise ValueError("轨迹时间戳不是递增的")

        self.times = times
        self.positions = positions
        self.duration = times[-1]

    def at(self, when):
        if when <= self.times[0]:
            return list(self.positions[0])
        if when >= self.times[-1]:
            return list(self.positions[-1])
        for index in range(1, len(self.times)):
            if when <= self.times[index]:
                span = self.times[index] - self.times[index - 1]
                ratio = 0.0 if span <= 0 else (when - self.times[index - 1]) / span
                return [a + (b - a) * ratio for a, b in zip(
                    self.positions[index - 1], self.positions[index])]
        return list(self.positions[-1])


class TrajectoryBridge(Node):
    def __init__(self):
        super().__init__("dummy_trajectory_bridge")

        self.declare_parameter("port", "/dev/ttyACM1")
        self.declare_parameter("action_name",
                               "dummy_arm_controller/follow_joint_trajectory")
        self.declare_parameter("control_hz", 12.0)
        self.declare_parameter("max_vel_deg_s", 20.0)
        self.declare_parameter("max_acc_deg_s2", 80.0)
        self.declare_parameter("stream_timeout_ms", 300)
        self.declare_parameter("limits_margin_deg", 1.0)
        self.declare_parameter("start_tolerance_deg", 15.0)
        self.declare_parameter("dry_run", True)
        self.declare_parameter("allow_motion", False)
        self.declare_parameter("enable_settle_s", 0.8)
        self.declare_parameter("begin_retries", 4)
        self.declare_parameter("begin_retry_delay_s", 0.5)
        self.declare_parameter("state_rate_hz", 5.0)

        self._port = self.get_parameter("port").value
        self._control_hz = float(self.get_parameter("control_hz").value)
        self._max_vel = float(self.get_parameter("max_vel_deg_s").value)
        self._max_acc = float(self.get_parameter("max_acc_deg_s2").value)
        self._stream_timeout = int(self.get_parameter("stream_timeout_ms").value)
        self._margin = float(self.get_parameter("limits_margin_deg").value)
        self._start_tolerance = float(
            self.get_parameter("start_tolerance_deg").value)
        self._dry_run = bool(self.get_parameter("dry_run").value)
        self._allow_motion = bool(self.get_parameter("allow_motion").value)
        self._enable_settle = float(
            self.get_parameter("enable_settle_s").value)
        self._begin_retries = int(self.get_parameter("begin_retries").value)
        self._begin_retry_delay = float(
            self.get_parameter("begin_retry_delay_s").value)

        self.link = BoardLink(self._port, 115_200)
        self._session_open = False
        # 串口是独占资源：空闲轮询与动作执行不能同时读，用锁串起来
        self._lock = threading.Lock()
        self._goal_active = False
        self._joint_pub = self.create_publisher(JointState, "joint_states", 10)

        self._group = ReentrantCallbackGroup()
        self._server = ActionServer(
            self,
            FollowJointTrajectory,
            self.get_parameter("action_name").value,
            execute_callback=self.execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._group,
        )
        self._state_timer = self.create_timer(
            1.0 / max(0.1, float(self.get_parameter("state_rate_hz").value)),
            self._idle_state_tick,
            callback_group=self._group)

        self.get_logger().info(
            "轨迹桥启动：port=%s action=%s %.0f Hz 限速 %.0f°/s 加速度 %.0f°/s² "
            "dry_run=%s allow_motion=%s" % (
                self._port, self.get_parameter("action_name").value,
                self._control_hz, self._max_vel, self._max_acc,
                self._dry_run, self._allow_motion))

    # ------------------------------------------------------------ 动作回调
    def _on_goal(self, goal_request):
        if not goal_request.trajectory.joint_names:
            self.get_logger().error("拒绝：轨迹没有关节名")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute(self, goal_handle):
        self._goal_active = True
        try:
            return self._dispatch(goal_handle)
        finally:
            self._goal_active = False

    def _dispatch(self, goal_handle):
        result = FollowJointTrajectory.Result()
        try:
            trajectory = _Trajectory(goal_handle.request.trajectory)
        except ValueError as exc:
            self.get_logger().error("轨迹无效：%s" % exc)
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = str(exc)
            goal_handle.abort()
            return result

        self.get_logger().info(
            "收到轨迹：%d 点 / %.2f s" % (
                len(trajectory.times), trajectory.duration))

        if self._dry_run:
            return self._run_dry(goal_handle, trajectory, result)
        if not self._allow_motion:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = "allow_motion 未打开；真动臂要 --ros-args -p allow_motion:=true"
            goal_handle.abort()
            return result
        return self._run_motion(goal_handle, trajectory, result)

    # ------------------------------------------------------------ 只走时间轴
    def _run_dry(self, goal_handle, trajectory, result):
        started = time.monotonic()
        ticks = 0
        worst = 0.0
        while True:
            elapsed = time.monotonic() - started
            if elapsed >= trajectory.duration:
                break
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                return result
            mark = time.monotonic()
            self._publish_feedback(goal_handle, trajectory.at(elapsed))
            spent = time.monotonic() - mark
            worst = max(worst, spent)
            if spent > 0.2:
                self.get_logger().info(
                    "反馈发布慢：%.2f s（第 %d 个周期）" % (spent, ticks))
            ticks += 1
            time.sleep(1.0 / self._control_hz)

        self._publish_feedback(goal_handle, trajectory.at(trajectory.duration))
        self.get_logger().info(
            "dry_run 完成：%d 个周期，未下发任何指令（最慢一次发布 %.2f s，"
            "实际用时 %.1f s / 轨迹 %.1f s）" % (
                ticks, worst, time.monotonic() - started, trajectory.duration))
        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result

    # ------------------------------------------------------------ 真机执行
    def _run_motion(self, goal_handle, trajectory, result):
        try:
            actual = read_joint_angles(self.link)
        except (BoardError, TimeoutError) as exc:
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = "读不到当前关节角：%s" % exc
            goal_handle.abort()
            return result

        start = trajectory.at(0.0)
        deviation = max(abs(a - b) for a, b in zip(start, actual))
        self.get_logger().info(
            "当前实测 %s°；轨迹起点 %s°；最大偏差 %.2f°" % (
                ",".join("%.2f" % v for v in actual),
                ",".join("%.2f" % v for v in start), deviation))
        if deviation > self._start_tolerance:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = (
                "轨迹起点与实测差 %.1f° > %.1f°" % (deviation, self._start_tolerance))
            self.get_logger().error(result.error_string)
            goal_handle.abort()
            return result

        clamped = [self._clamp(q) for q in (start, trajectory.at(trajectory.duration))]
        correction = max(abs(a - b) for a, b in zip(clamped[0], start))
        if correction > 0.01:
            self.get_logger().warn(
                "起点有 %d 个关节在限位外，首帧会先夹到限位（最大 %.2f°）" % (
                    sum(1 for a, b in zip(clamped[0], start) if abs(a - b) > 0.01),
                    correction))

        try:
            with self._lock:
                self.link.exec_source(PREPARE_SOURCE, tag="__PREP__", timeout=20.0)
            time.sleep(self._enable_settle)
            last_error = None
            for attempt in range(max(1, self._begin_retries)):
                try:
                    with self._lock:
                        self.link.exec_source(SETUP_SOURCE % {
                            "timeout": self._stream_timeout,
                            "vel": self._max_vel,
                            "acc": self._max_acc,
                        }, tag="__SES__%d" % attempt, timeout=20.0)
                    last_error = None
                    break
                except (BoardError, TimeoutError) as exc:
                    last_error = exc
                    self.get_logger().warn(
                        "进入流式模式失败（第 %d 次）：%s" % (attempt + 1, exc))
                    time.sleep(self._begin_retry_delay)
            if last_error is not None:
                raise last_error
            self._session_open = True
            self.get_logger().info("流式会话已建立（看门狗 %d ms）" % self._stream_timeout)
        except (BoardError, TimeoutError) as exc:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = "建立流式会话失败：%s" % exc
            self.get_logger().error(result.error_string)
            goal_handle.abort()
            return result

        started = time.monotonic()
        tick_index = 0
        period = 1.0 / self._control_hz
        rejected = 0
        max_lag = 0.0
        try:
            while True:
                elapsed = time.monotonic() - started
                if elapsed >= trajectory.duration:
                    break
                if goal_handle.is_cancel_requested:
                    self.get_logger().warn("收到取消请求，停在当前目标")
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    return result

                target = self._clamp(trajectory.at(elapsed))
                joints, seq, was_rejected, _clamped = self._exchange(target)
                if was_rejected:
                    rejected += 1
                if seq is None:
                    self.get_logger().warn("板端没有返回流式序号（可能没使能）")
                if joints:
                    self._publish_joint_state(joints)

                self._publish_feedback(goal_handle, target)

                tick_index += 1

                lag = time.monotonic() - (started + tick_index * period)
                max_lag = max(max_lag, lag)
                due = started + tick_index * period
                wait = due - time.monotonic()
                if wait > 0:
                    time.sleep(wait)

            final = self._clamp(trajectory.at(trajectory.duration))
            # 到点后继续喂同一个目标：主控在会话结束时按限速减速，若此时还在
            # 追赶就会停在半路，所以固定再压 2 s 让它收敛到位
            settle_start = time.monotonic()
            while time.monotonic() - settle_start < 2.0:
                joints, _seq, _rejected, _clamped = self._exchange(final)
                if joints:
                    self._publish_joint_state(joints)
                time.sleep(1.0 / self._control_hz)

            self.get_logger().info(
                "轨迹执行完成：%d 个周期、被拒 %d 次、最大滞后 %.0f ms" % (
                    tick_index, rejected, max_lag * 1000.0))
            self._publish_feedback(goal_handle, final)
            goal_handle.succeed()
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            return result
        except (BoardError, TimeoutError) as exc:
            self.get_logger().error("执行中断：%s" % exc)
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = str(exc)
            return result
        finally:
            self._close_session()

    # ------------------------------------------------------------ 通信细节
    def _clamp(self, angles):
        out = []
        for value, (low, high) in zip(angles, JOINT_LIMITS_DEG):
            out.append(min(max(value, low + self._margin), high - self._margin))
        return out

    def _exchange(self, target_deg):
        text = ",".join("%.2f" % value for value in target_deg)
        expression = (
            "((_TRJ.exchange((%s),(0.0,0.0,0.0,0.0,0.0,0.0))), "
            "(_TRJ.last_state.joints, _TRJ.last_state.seq, "
            "_TRJ.last_state.rejected, _TRJ.last_state.clamped))[1]" % text)
        with self._lock:
            raw = self.link.eval(expression, tag="__EX__", timeout=5.0)
        try:
            joints, seq, rejected, clamped = ast.literal_eval(raw)
        except (ValueError, SyntaxError) as exc:
            raise BoardError("流式回包格式不对：%r（%s）" % (raw, exc))
        return ([float(v) for v in joints], None if seq is None else int(seq),
                bool(rejected), bool(clamped))

    def _publish_feedback(self, goal_handle, positions_deg):
        feedback = FollowJointTrajectory.Feedback()
        feedback.header.stamp = self.get_clock().now().to_msg()
        feedback.joint_names = list(JOINT_NAMES)
        feedback.desired.positions = [math.radians(v) for v in positions_deg]
        feedback.actual.positions = list(feedback.desired.positions)
        goal_handle.publish_feedback(feedback)

    def _publish_joint_state(self, angles_deg):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = [math.radians(v) for v in angles_deg]
        # MoveIt 的状态监控要求六轴位置、速度都齐全；速度这里不测，补零
        msg.velocity = [0.0] * len(JOINT_NAMES)
        self._joint_pub.publish(msg)

    def _idle_state_tick(self):
        """没有动作时低频读一次真实关节角，喂 /joint_states 给 MoveIt。"""

        if self._goal_active or not self._lock.acquire(blocking=False):
            return
        try:
            angles = read_joint_angles(self.link, 60)
        except (BoardError, TimeoutError, OSError):
            return
        finally:
            self._lock.release()
        self._publish_joint_state(angles)

    def _close_session(self):
        if not self._session_open:
            return
        self._session_open = False
        try:
            with self._lock:
                self.link.exec_source(TEARDOWN_SOURCE, tag="__TRE__", timeout=15.0)
            self.get_logger().info("流式会话已关闭（按板端限速减速）")
        except (BoardError, TimeoutError) as exc:
            self.get_logger().error("关闭流式会话失败：%s" % exc)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
