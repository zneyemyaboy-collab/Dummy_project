"""把 K230 的关节角搬进 ROS 2 的 /joint_states。

数据链路：/dev/ttyACM1 → friendly REPL → ``dc.joint_angles(True,60)``（单位 deg）
→ 转弧度 → sensor_msgs/JointState。板端关节序号与 URDF 的 j1～j6 一一对应。

这个节点是只读的：不调用任何运动接口。运动由后续的 FollowJointTrajectory
动作服务器负责，并必须先取得 I_UNDERSTAND_MOTION 令牌。
"""

import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from dummy_driver.board import BoardLink, read_joint_angles

DEFAULT_JOINTS = ["j1", "j2", "j3", "j4", "j5", "j6"]


class BoardBridge(Node):
    def __init__(self):
        super().__init__("dummy_driver")

        self.declare_parameter("port", "/dev/ttyACM1")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("read_wait_ms", 60)
        self.declare_parameter("joint_names", DEFAULT_JOINTS)

        self._port = str(self.get_parameter("port").value)
        self._baudrate = int(self.get_parameter("baudrate").value)
        rate_hz = float(self.get_parameter("rate_hz").value)
        self._read_wait_ms = int(self.get_parameter("read_wait_ms").value)
        self._joint_names = [str(item) for item in
                             self.get_parameter("joint_names").value]
        if len(self._joint_names) != 6:
            raise ValueError("joint_names 必须是 6 个名字")

        self._publisher = self.create_publisher(JointState, "joint_states", 10)
        self._link = None
        self._next_retry = 0.0
        self._logged = False

        if rate_hz <= 0.0:
            raise ValueError("rate_hz 必须大于 0")
        self._timer = self.create_timer(1.0 / rate_hz, self._poll)
        self.get_logger().info(
            "dummy_driver 启动：port=%s baud=%d rate=%.1f Hz joint=%s"
            % (self._port, self._baudrate, rate_hz, ",".join(self._joint_names)))

    # ------------------------------------------------------------------ 串口
    def _connect(self) -> bool:
        if self._link is not None:
            return True
        if time.monotonic() < self._next_retry:
            return False

        link = BoardLink(self._port, self._baudrate)
        try:
            link.open()
        except Exception as exc:                    # 端口被工作台占用、板端没上电
            self._next_retry = time.monotonic() + 2.0
            self.get_logger().warn("打开 %s 失败：%s（2 秒后重试）"
                                   % (self._port, exc))
            return False

        self._link = link
        self._logged = False
        self.get_logger().info("%s 已连接并进入 friendly REPL" % self._port)
        return True

    def _drop(self, reason: str) -> None:
        if self._link is not None:
            self._link.close()
            self._link = None
        self._next_retry = time.monotonic() + 1.0
        self.get_logger().error("%s；1 秒后重连" % reason)

    # ------------------------------------------------------------------ 轮询
    def _poll(self) -> None:
        if not self._connect():
            return

        try:
            degrees = read_joint_angles(self._link, self._read_wait_ms)
        except Exception as exc:
            self._drop("读取关节角失败：%s" % exc)
            return

        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(self._joint_names)
        message.position = [math.radians(value) for value in degrees]
        self._publisher.publish(message)

        if not self._logged:
            self._logged = True
            self.get_logger().info(
                "首帧关节角(deg)：%s"
                % ", ".join("%.2f" % value for value in degrees))

    def destroy_node(self):
        if self._link is not None:
            self._link.close()
            self._link = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BoardBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
