"""启动串口桥：把 K230 的关节角发布成 /joint_states。

用法：
  ros2 launch dummy_driver board.launch.py port:=auto
  需明确选择观察话题才能接入 RViz，不与实机执行进程共用串口。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="auto"),
        DeclareLaunchArgument("rate_hz", default_value="10.0"),
        Node(
            package="dummy_driver",
            executable="board_bridge",
            name="dummy_driver",
            output="screen",
            parameters=[{
                "port": LaunchConfiguration("port"),
                "rate_hz": ParameterValue(LaunchConfiguration("rate_hz"), value_type=float),
            }],
        ),
    ])
