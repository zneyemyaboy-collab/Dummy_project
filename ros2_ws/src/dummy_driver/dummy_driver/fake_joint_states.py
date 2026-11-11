"""没有真机时发布一个固定的关节状态，便于在 RViz / MoveIt 里看模型和试规划。

默认姿态就是观察位（j3 取限位中点），与 initial_positions.yaml 一致。
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

DEFAULT_POSITIONS = [0.0, 0.0, 1.876228946, 0.0, 0.0, 0.0]
DEFAULT_NAMES = ["j1", "j2", "j3", "j4", "j5", "j6"]


class FakeJointStates(Node):
    def __init__(self):
        super().__init__("fake_joint_states")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("positions", DEFAULT_POSITIONS)

        rate_hz = float(self.get_parameter("rate_hz").value)
        self._names = DEFAULT_NAMES
        self._positions = [float(value) for value in
                           self.get_parameter("positions").value]
        if len(self._positions) != 6:
            raise ValueError("positions 必须是 6 个弧度值")

        self._publisher = self.create_publisher(JointState, "joint_states", 10)
        self._timer = self.create_timer(1.0 / rate_hz, self._publish)
        self.get_logger().info(
            "假关节状态：%s" % ", ".join(
                "%s=%.3f" % (name, value)
                for name, value in zip(self._names, self._positions)))

    def _publish(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(self._names)
        message.position = list(self._positions)
        self._publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = FakeJointStates()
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
