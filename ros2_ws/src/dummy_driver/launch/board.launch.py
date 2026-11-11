"""启动串口桥：把 K230 的关节角发布成 /joint_states。

用法：
  ros2 launch dummy_driver board.launch.py port:=/dev/ttyACM1
  ros2 launch dummy_description display.launch.py joint_states:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyACM1"),
        DeclareLaunchArgument("rate_hz", default_value="10.0"),
        Node(
            package="dummy_driver",
            executable="board_bridge",
            name="dummy_driver",
            output="screen",
            parameters=[{
                "port": LaunchConfiguration("port"),
                "rate_hz": LaunchConfiguration("rate_hz"),
            }],
        ),
    ])
