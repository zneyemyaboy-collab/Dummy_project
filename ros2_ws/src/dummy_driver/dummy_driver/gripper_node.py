"""夹爪服务：``/gripper/open``、``/gripper/close``、``/gripper/status``。

真实下发走板端 ``local_gripper``（PCA9685 CH0，脉宽 700–2000 µs）。默认
``close_pulse_us=1100``：K230_Dummy_USB/cli/gripper_settings.py 里记录的 25 mm
方块实测夹住位置（1300 µs 开口太大夹不住，1700 µs 更夹不住）。

板端这个模块自己会检查运动授权（``_require_risk_authorization('motion')``）
和 controller ready 状态，所以第一次写脉宽之前先执行一次 ``arm_motion`` +
``robot_enable`` + ``local_gripper.enable()``，之后复用同一个 REPL 会话。

安全开关与 trajectory_bridge 一致：

* ``dry_run``（默认 true）只打印、不碰板子；
* ``allow_gripper``（默认 false）打开才真的下发脉宽。

``/gripper/status`` 是只读的，dry_run 下也会去板上读真实状态。
"""

import ast
import threading

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from .board import BoardError, BoardLink

# 夹爪写入要求 controller 处于 motion 授权 + ready；和 trajectory_bridge 一样
PREPARE_SOURCE = (
    "import dummy_controller as _dc\n"
    "_dc.arm_motion('I_UNDERSTAND_MOTION')\n"
    "_dc.robot_enable(True)\n"
    "import local_gripper as _lg\n"
    "_lg.enable()"
)


class GripperNode(Node):
    def __init__(self):
        super().__init__("dummy_gripper")

        self.declare_parameter("port", "/dev/ttyACM1")
        self.declare_parameter("open_pulse_us", 2000)
        self.declare_parameter("close_pulse_us", 1100)
        self.declare_parameter("dry_run", True)
        self.declare_parameter("allow_gripper", False)

        self._port = self.get_parameter("port").value
        self._open_pulse = int(self.get_parameter("open_pulse_us").value)
        self._close_pulse = int(self.get_parameter("close_pulse_us").value)
        self._dry_run = bool(self.get_parameter("dry_run").value)
        self._allow = bool(self.get_parameter("allow_gripper").value)

        self.link = BoardLink(self._port)
        self._lock = threading.Lock()
        self._prepared = False

        # 夹爪是独立串口使用者，和轨迹桥不能同时跑；这里自己串行化
        group = ReentrantCallbackGroup()
        self.create_service(Trigger, "gripper/open", self._on_open,
                            callback_group=group)
        self.create_service(Trigger, "gripper/close", self._on_close,
                            callback_group=group)
        self.create_service(Trigger, "gripper/status", self._on_status,
                            callback_group=group)

        self.get_logger().info(
            "夹爪服务启动：port=%s open=%dus close=%dus dry_run=%s "
            "allow_gripper=%s" % (
                self._port, self._open_pulse, self._close_pulse,
                self._dry_run, self._allow))

    # ------------------------------------------------------------ 服务回调
    def _on_open(self, _request, response):
        return self._set_pulse(self._open_pulse, "张开", response)

    def _on_close(self, _request, response):
        return self._set_pulse(self._close_pulse, "夹紧", response)

    def _on_status(self, _request, response):
        try:
            state = self._read_status()
        except (BoardError, TimeoutError, OSError) as exc:
            response.success = False
            response.message = "读夹爪状态失败：%s" % exc
            return response
        response.success = True
        response.message = "status=%s" % state
        return response

    # ------------------------------------------------------------ 落盘动作
    def _set_pulse(self, pulse_us, label, response):
        if self._dry_run:
            # 离线串流程时按成功应答，否则抓取顺序会在这里中断
            self.get_logger().info(
                "dry_run：%s（%d µs），没有下发" % (label, pulse_us))
            response.success = True
            response.message = "dry_run：未下发 %d µs" % pulse_us
            return response
        if not self._allow:
            response.success = False
            response.message = (
                "allow_gripper 未打开；真动夹爪要 --ros-args -p allow_gripper:=true")
            return response

        try:
            with self._lock:
                self._prepare()
                text = self.link.eval(
                    "__import__('local_gripper').set_pulse_us(%d)" % pulse_us,
                    tag="__GRIP__", timeout=10.0)
        except (BoardError, TimeoutError, OSError) as exc:
            self.get_logger().error("%s失败：%s" % (label, exc))
            response.success = False
            response.message = "%s失败：%s" % (label, exc)
            return response

        self.get_logger().info("%s完成：%d µs → %s" % (label, pulse_us, text))
        response.success = True
        response.message = "%s：%d µs → %s" % (label, pulse_us, text)
        return response

    def _prepare(self):
        if self._prepared:
            return
        self.link.exec_source(PREPARE_SOURCE, tag="__GPREP__", timeout=20.0)
        # enable() 之后夹爪仍有上一次的脉宽，这里不主动写位置
        self._prepared = True
        self.get_logger().info("板端 local_gripper 已初始化（motion 授权已取得）")

    def _read_status(self):
        with self._lock:
            text = self.link.eval(
                "__import__('local_gripper').status()", tag="__GSTAT__",
                timeout=10.0)
        try:
            state = ast.literal_eval(text)
        except (ValueError, SyntaxError):
            return text
        if isinstance(state, dict):
            return {key: state[key] for key in sorted(state)}
        return state


def main(args=None):
    rclpy.init(args=args)
    node = GripperNode()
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
