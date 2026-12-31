"""顶抓，悬停段在 MoveIt 当前规划场景逐点验碰，下探及抬升用笛卡尔插补。"""

import math
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetCartesianPath, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .grasp_geometry import (grasp_waypoints, joint_move_duration,
                             quaternion_down, trapezoid_fraction,
                             yaw_from_quaternion)

JOINT_NAMES = ("j1", "j2", "j3", "j4", "j5", "j6")


class GraspNode(Node):
    def __init__(self):
        super().__init__("dummy_grasp")

        self.declare_parameter("target_topic", "/target_pose")
        self.declare_parameter("frame_id", "base")
        self.declare_parameter("group_name", "dummy_arm")
        self.declare_parameter("tip_link", "gripper_center")
        self.declare_parameter("action_name",
                               "dummy_arm_controller/follow_joint_trajectory")
        self.declare_parameter("hover_m", 0.06)
        self.declare_parameter("grasp_offset_m", 0.0)
        self.declare_parameter("lift_m", 0.05)
        self.declare_parameter("yaw_offset_deg", 0.0)
        self.declare_parameter("max_step_m", 0.005)
        self.declare_parameter("velocity_scale", 0.2)
        self.declare_parameter("max_velocity_deg_s", 20.0)
        self.declare_parameter("max_acceleration_deg_s2", 80.0)
        self.declare_parameter("ik_timeout_s", 0.5)
        self.declare_parameter("allow_motion", False)
        self.declare_parameter("close_gripper", True)
        self.declare_parameter("gripper_service", "/gripper/close")
        self.declare_parameter("cartesian_timeout_s", 15.0)
        self.declare_parameter("move_timeout_s", 60.0)
        self.declare_parameter("execute_extra_s", 20.0)

        self._frame = self.get_parameter("frame_id").value
        self._group = self.get_parameter("group_name").value
        self._tip = self.get_parameter("tip_link").value
        self._hover = float(self.get_parameter("hover_m").value)
        self._offset = float(self.get_parameter("grasp_offset_m").value)
        self._lift = float(self.get_parameter("lift_m").value)
        self._yaw_offset = float(self.get_parameter("yaw_offset_deg").value)
        self._max_step = float(self.get_parameter("max_step_m").value)
        self._vel_scale = float(self.get_parameter("velocity_scale").value)
        self._max_vel = float(
            self.get_parameter("max_velocity_deg_s").value) * self._vel_scale
        self._max_acc = float(
            self.get_parameter("max_acceleration_deg_s2").value) * self._vel_scale
        self._ik_timeout = float(self.get_parameter("ik_timeout_s").value)
        self._allow_motion = bool(self.get_parameter("allow_motion").value)
        self._close_gripper = bool(self.get_parameter("close_gripper").value)
        self._gripper_service = self.get_parameter("gripper_service").value
        self._cartesian_timeout = float(
            self.get_parameter("cartesian_timeout_s").value)
        self._move_timeout = float(self.get_parameter("move_timeout_s").value)
        self._execute_extra = float(
            self.get_parameter("execute_extra_s").value)

        self._target = None
        self._joints = None
        self._joint_time = 0.0
        self._busy = False
        self._stop = threading.Event()
        self._active_goal = None
        self._lock = threading.Lock()

        group = ReentrantCallbackGroup()
        self.create_subscription(PoseStamped, self.get_parameter(
            "target_topic").value, self._on_target, 10, callback_group=group)
        self.create_subscription(JointState, "joint_states", self._on_joints,
                                 10, callback_group=group)
        self.create_service(Trigger, "grasp/run", self._on_run,
                            callback_group=group)
        self.create_service(Trigger, "grasp/stop", self._on_stop,
                            callback_group=group)

        self._traj_client = ActionClient(
            self, FollowJointTrajectory,
            self.get_parameter("action_name").value)
        self._cartesian_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path")
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self._validity = self.create_client(GetStateValidity,"/check_state_validity")
        self._gripper_client = self.create_client(Trigger, self._gripper_service)

        self.get_logger().info(
            "抓取节点启动：tip=%s frame=%s hover=%.0f mm lift=%.0f mm "
            "allow_motion=%s" % (
                self._tip, self._frame, self._hover * 1000.0,
                self._lift * 1000.0, self._allow_motion))

    # ------------------------------------------------------------ 输入
    def _on_target(self, message):
        with self._lock:
            self._target = message
        self.get_logger().info(
            "目标：x=%.3f y=%.3f z=%.3f（%s）" % (
                message.pose.position.x, message.pose.position.y,
                message.pose.position.z, message.header.frame_id))

    def _on_joints(self, message):
        index = {name: i for i, name in enumerate(message.name)}
        if not all(name in index for name in JOINT_NAMES):
            return
        if len(message.position)!=len(message.name) or len(index)!=len(message.name):
            return
        q = [message.position[index[name]] for name in JOINT_NAMES]
        if all(math.isfinite(v) for v in q):
            self._joints = q
            self._joint_time = time.monotonic()

    # ------------------------------------------------------------ 服务
    def _on_stop(self, _request, response):
        self._stop.set()
        goal = self._active_goal
        if goal is not None:
            goal.cancel_goal_async()
        response.success = True
        response.message = "已请求停止" if self._busy else "当前没有在执行"
        return response

    def _on_run(self, _request, response):
        if self._busy:
            response.success = False
            response.message = "正在执行上一次抓取"
            return response
        if not self._allow_motion:
            response.success = False
            response.message = (
                "allow_motion 未打开；真动臂要 --ros-args -p allow_motion:=true")
            return response
        with self._lock:
            target = self._target
        if target is None:
            response.success = False
            response.message = "还没有目标：先发一条 %s" % self.get_parameter(
                "target_topic").value
            return response

        with self._lock:
            self._busy = True
            self._stop.clear()
        threading.Thread(target=self._run_sequence, args=(target,),
                         daemon=True).start()
        response.success = True
        response.message = "已开始：上方 → 下探 → 合爪 → 抬升"
        return response

    # ------------------------------------------------------------ 主流程
    def _run_sequence(self, target):
        started = time.monotonic()
        try:
            self._sequence(target)
            self.get_logger().info(
                "抓取完成，用时 %.1f s" % (time.monotonic() - started))
        except Exception as exc:  # noqa: BLE001 - 任何一步失败都要如实报出来
            self.get_logger().error("抓取中断：%s" % exc)
        finally:
            with self._lock:
                self._busy = False
                self._active_goal = None

    def _sequence(self, target):
        joints = self._wait_joints(5.0)
        if target.header.frame_id != self._frame:
            raise RuntimeError("抓取目标不属于当前基座坐标系")
        pose = target.pose
        yaw = yaw_from_quaternion(
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w)) + self._yaw_offset
        quaternion = quaternion_down(yaw)
        hover, grasp, lift = grasp_waypoints(
            (pose.position.x, pose.position.y, pose.position.z),
            yaw, self._hover, self._offset, self._lift)
        self.get_logger().info(
            "航点：hover=(%.3f, %.3f, %.3f) grasp=(%.3f, %.3f, %.3f) "
            "lift=(%.3f, %.3f, %.3f)，yaw=%.1f°" % (hover + grasp + lift + (yaw,)))

        grasp_quaternion = Quaternion(
            x=quaternion[0], y=quaternion[1],
            z=quaternion[2], w=quaternion[3])

        # 1) 解悬停位的 IK，再在关节空间走到那里
        hover_joints = self._compute_ik(
            self._pose(hover, grasp_quaternion), joints)
        approach = self._joint_trajectory(joints, hover_joints)
        self._validate_path(approach)
        self._execute(approach)
        joints = list(hover_joints)

        # 2) 直线下探到抓取位
        trajectory = self._cartesian(
            joints, [self._pose(grasp, grasp_quaternion)])
        self._execute(trajectory)
        joints = self._trajectory_end(trajectory)

        # 3) 合爪（夹爪节点自己还有 allow_gripper 开关）
        if self._close_gripper:
            self._call_gripper()

        # 4) 直线抬升
        trajectory = self._cartesian(
            joints, [self._pose(lift, grasp_quaternion)])
        self._execute(trajectory)

    @staticmethod
    def _pose(position, orientation):
        return Pose(position=Point(x=float(position[0]),
                                   y=float(position[1]),
                                   z=float(position[2])),
                    orientation=orientation)

    # ------------------------------------------------------------ 动作细节
    def _compute_ik(self, pose, seed):
        """解悬停位的关节角；``seed`` 用当前关节角，解的姿态最近。"""
        if self._stop.is_set():
            raise RuntimeError("已请求停止")
        if not self._ik_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("MoveIt 没起来：等不到 /compute_ik")

        request = GetPositionIK.Request()
        info = request.ik_request
        info.group_name = self._group
        info.ik_link_name = self._tip
        info.avoid_collisions = True
        info.timeout = Duration(sec=int(self._ik_timeout),
                                nanosec=int((self._ik_timeout % 1) * 1e9))
        info.pose_stamped = PoseStamped(
            header=Header(frame_id=self._frame,
                          stamp=self.get_clock().now().to_msg()),
            pose=pose)
        info.robot_state.joint_state.name = list(JOINT_NAMES)
        info.robot_state.joint_state.position = [float(v) for v in seed]
        info.robot_state.is_diff = False

        response = self._wait(self._ik_client.call_async(request),
                              self._ik_timeout + 5.0, "求悬停位 IK")
        code = response.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                "悬停位 IK 失败，error_code=%d（超出工作空间或撞到场景）" % code)
        index = {name: i for i, name in enumerate(
            response.solution.joint_state.name)}
        if not all(name in index for name in JOINT_NAMES):
            raise RuntimeError("IK 解的关节名不全：%s" % (
                response.solution.joint_state.name,))
        solution = [response.solution.joint_state.position[index[name]]
                    for name in JOINT_NAMES]
        self.get_logger().info(
            "悬停位 IK：%s（度）" % ", ".join(
                "%.1f" % math.degrees(v) for v in solution))
        return solution

    def _joint_trajectory(self, start, end):
        """关节空间梯形（或三角形）速度插值，峰值不超过 ``max_velocity``。"""
        if self._stop.is_set():
            raise RuntimeError("已请求停止")
        delta = [b - a for a, b in zip(start, end)]
        distance = max(abs(math.degrees(v)) for v in delta)
        if distance < 1e-6:
            raise RuntimeError("已经在悬停位上，不需要移动")

        vmax = max(self._max_vel, 1.0)
        amax = max(self._max_acc, 1.0)
        duration = joint_move_duration(distance, vmax, amax)

        steps = max(int(math.ceil(duration / 0.1)), 2)
        trajectory = JointTrajectory()
        trajectory.joint_names = list(JOINT_NAMES)
        for i in range(steps + 1):
            when = duration * i / steps
            fraction = trapezoid_fraction(when, duration, distance, vmax, amax)
            point = JointTrajectoryPoint()
            point.positions = [a + math.radians(d * fraction)
                               for a, d in zip(start, delta)]
            point.time_from_start = Duration(
                sec=int(when), nanosec=int((when % 1) * 1e9))
            trajectory.points.append(point)

        self.get_logger().info(
            "关节空间移动：最大 %.1f°，用时 %.1f s（峰速 %.1f°/s）" % (
                distance, duration, min(vmax, math.sqrt(distance * amax))))
        return trajectory

    def _validate_path(self, trajectory):
        if not self._validity.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("缺少规划场景检查服务")
        knots = [point.positions for point in trajectory.points]
        previous = knots[0]
        for point in knots:
            size = max(abs(x-y) for x,y in zip(point, previous))
            steps = max(1, math.ceil(size/math.radians(.5)))
            for i in range(1,steps+1):
                if self._stop.is_set():
                    raise RuntimeError("取消抓取")
                req = GetStateValidity.Request()
                req.group_name = self._group
                req.robot_state.joint_state.name = list(trajectory.joint_names)
                req.robot_state.joint_state.position = [
                    float(x+(y-x)*i/steps) for x,y in zip(previous,point)]
                res = self._wait(self._validity.call_async(req), 2., "悬停路径验碰")
                if not res.valid:
                    raise RuntimeError("规划场景不允许通过悬停路径")
            previous = point

    def _cartesian(self, joints, poses):
        if self._stop.is_set():
            raise RuntimeError("已请求停止")
        if not self._cartesian_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("MoveIt 没起来：等不到 /compute_cartesian_path")

        request = GetCartesianPath.Request()
        request.header.frame_id = self._frame
        request.header.stamp = self.get_clock().now().to_msg()
        request.start_state.joint_state.name = list(JOINT_NAMES)
        request.start_state.joint_state.position = [float(v) for v in joints]
        request.start_state.is_diff = False
        request.group_name = self._group
        request.link_name = self._tip
        request.waypoints = list(poses)
        request.max_step = self._max_step
        request.jump_threshold = 0.0
        request.avoid_collisions = True

        response = self._wait(self._cartesian_client.call_async(request),
                              self._cartesian_timeout, "笛卡尔插补")
        fraction = response.fraction
        points = response.solution.joint_trajectory.points
        self.get_logger().info(
            "笛卡尔插补：%.0f%%（%d 个点）" % (fraction * 100.0, len(points)))
        if response.error_code.val != MoveItErrorCodes.SUCCESS or not 0.999 <= fraction <= 1.:
            raise RuntimeError(
                "直线插补只到 %.0f%%，目标不可达或被判碰撞" % (fraction * 100.0))
        trajectory = response.solution.joint_trajectory
        if not trajectory.points:
            raise RuntimeError("笛卡尔插补没有返回轨迹点")
        if not trajectory.joint_names:
            trajectory.joint_names = list(JOINT_NAMES)
        return trajectory

    def _execute(self, trajectory):
        if self._stop.is_set():
            raise RuntimeError("已请求停止")
        if not self._traj_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(
                "轨迹桥没起来：等不到 follow_joint_trajectory")

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        goal_handle = self._wait(self._traj_client.send_goal_async(goal),
                                 self._move_timeout, "发送轨迹")
        if not goal_handle.accepted:
            raise RuntimeError("轨迹桥拒绝了轨迹")
        with self._lock:
            self._active_goal = goal_handle

        duration = trajectory.points[-1].time_from_start.sec + \
            trajectory.points[-1].time_from_start.nanosec * 1e-9
        result = self._wait(goal_handle.get_result_async(),
                            duration + self._execute_extra, "等待轨迹执行")
        if result.status != 4 or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:  # GoalStatus.STATUS_SUCCEEDED
            raise RuntimeError("轨迹执行未成功，status=%d" % result.status)

    def _call_gripper(self):
        if self._stop.is_set():
            raise RuntimeError("已取消，未发出夹爪请求")
        if not self._gripper_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("夹爪服务没起来：等不到 %s" % self._gripper_service)
        if self._stop.is_set():
            raise RuntimeError("已取消，未发出夹爪请求")
        response = self._wait(self._gripper_client.call_async(Trigger.Request()),
                              10.0, "调用夹爪服务")
        if not response.success:
            raise RuntimeError("夹爪没合上：%s" % response.message)
        self.get_logger().info("夹爪：%s" % response.message)

    # ------------------------------------------------------------ 工具
    def _trajectory_end(self, trajectory):
        if not trajectory.points:
            raise RuntimeError("轨迹没有点")
        last = trajectory.points[-1].positions
        names = trajectory.joint_names or JOINT_NAMES
        index = {name: i for i, name in enumerate(names)}
        if all(name in index for name in JOINT_NAMES):
            return [last[index[name]] for name in JOINT_NAMES]
        return list(last)

    def _wait_joints(self, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._joints is not None and time.monotonic()-self._joint_time<.6:
                return list(self._joints)
            time.sleep(0.02)
        raise RuntimeError("等不到 /joint_states")

    def _wait(self, future, timeout_s, what):
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if self._stop.is_set():
                raise RuntimeError("已请求停止（%s）" % what)
            if time.monotonic() > deadline:
                raise RuntimeError("%s超时（%.0f s）" % (what, timeout_s))
            time.sleep(0.02)
        if future.exception() is not None:
            raise RuntimeError("%s失败：%s" % (what, future.exception()))
        return future.result()


def main(args=None):
    rclpy.init(args=args)
    node = GraspNode()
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
