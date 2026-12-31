"""PCA9685 夹爪使用已有授权，不使能整臂。模拟模式完全离线。"""

import ast
import threading

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from .board import BoardError, BoardLink

PREPARE_SOURCE = "import local_gripper as _lg\n_lg.enable()"


class GripperNode(Node):
    def __init__(self, *, link=None, lock=None, busy=None):
        super().__init__("dummy_gripper")

        self.declare_parameter("port", "auto")
        self.declare_parameter("open_pulse_us", 2000)
        self.declare_parameter("close_pulse_us", 1100)
        self.declare_parameter("dry_run", True)
        self.declare_parameter("allow_gripper", False)

        self._port = self.get_parameter("port").value
        self._open_pulse = int(self.get_parameter("open_pulse_us").value)
        self._close_pulse = int(self.get_parameter("close_pulse_us").value)
        self._dry_run = bool(self.get_parameter("dry_run").value)
        self._allow = bool(self.get_parameter("allow_gripper").value)

        self._shared = link is not None
        self.link = link if self._shared else BoardLink(self._port)
        self._lock = lock or threading.Lock()
        self._busy = busy or (lambda:False)
        self._prepared = False

        if not (700 <= self._close_pulse < self._open_pulse <= 2000):
            raise ValueError("夹爪参数超过现有标定范围或方向有误")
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

    def destroy_node(self):
        if not self._shared:
            self.link.close()
        return super().destroy_node()

    def _on_status(self, _request, response):
        if self._dry_run:
            response.success = False
            response.message = "dry_run 未连接，夹爪状态未知"
            return response
        try:
            state = self._read_status()
        except (BoardError, TimeoutError, OSError, ValueError) as exc:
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
                if self._busy():
                    raise BoardError("轨迹执行中，夹爪操作被拒绝")
                self._prepare()
                text = self.link.eval(
                    "__import__('local_gripper').set_pulse_us(%d)" % pulse_us,
                    tag="__GRIP__", timeout=10.0)
        except (BoardError, TimeoutError, OSError, ValueError) as exc:
            self.get_logger().error("%s失败：%s" % (label, exc))
            response.success = False
            response.message = "%s失败：%s" % (label, exc)
            return response

        self.get_logger().info("%s指令已回执，未测开度：%d µs → %s" % (label, pulse_us, text))
        response.success = True
        response.message = "%s：%d µs → %s" % (label, pulse_us, text)
        return response

    def _prepare(self):
        if self._prepared and self.link.is_open:
            return
        self.link.exec_source(PREPARE_SOURCE, tag="__GPREP__", timeout=20.0)
        # enable() 之后夹爪仍有上一次的脉宽，这里不主动写位置
        self._prepared = True
        self.get_logger().info("板端 local_gripper 已初始化")

    def _read_status(self):
        with self._lock:
            if self._busy():
                raise BoardError("轨迹执行中，暂不查询夹爪")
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
