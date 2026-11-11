"""抓取闭环：夹爪服务 + 抓取顺序节点。

典型用法（真机）：

    ros2 launch dummy_driver board.launch.py                       # 真机 /joint_states
    ros2 launch dummy_moveit_config demo.launch.py board:=true allow_motion:=true
    ros2 launch dummy_driver grasp.launch.py dry_run:=false allow_gripper:=true \
        allow_motion:=true
    ros2 topic pub --once /target_pose geometry_msgs/msg/PoseStamped \
        "{header: {frame_id: base}, pose: {position: {x: 0.20, y: 0.0, z: 0.02}}}"
    ros2 service call /grasp/run std_srvs/srv/Trigger

只验证规划、不动硬件（虚拟关节 + dry_run 轨迹桥）：

    ros2 launch dummy_moveit_config demo.launch.py fake_joints:=true
    ros2 launch dummy_driver grasp.launch.py allow_motion:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyACM1",
                              description="K230 REPL 串口（夹爪走同一个口）"),
        DeclareLaunchArgument("dry_run", default_value="true",
                              description="夹爪只打印不下发"),
        DeclareLaunchArgument("allow_gripper", default_value="false",
                              description="是否真的下发夹爪脉宽"),
        DeclareLaunchArgument("allow_motion", default_value="false",
                              description="是否允许 /grasp/run 真的动臂"),
        DeclareLaunchArgument("grasp_offset_m", default_value="0.0",
                              description="夹爪中心相对方块中心的抓取高度偏移"),
        DeclareLaunchArgument("target_topic", default_value="/target_pose",
                              description="目标位姿话题"),
        DeclareLaunchArgument("open_pulse_us", default_value="2000",
                              description="张开脉宽（700–2000）"),
        DeclareLaunchArgument("close_pulse_us", default_value="1100",
                              description="夹紧脉宽；1100 是 25 mm 方块实测位置"),

        Node(
            package="dummy_driver",
            executable="gripper_node",
            name="dummy_gripper",
            output="screen",
            parameters=[{
                "port": LaunchConfiguration("port"),
                "open_pulse_us": ParameterValue(
                    LaunchConfiguration("open_pulse_us"), value_type=int),
                "close_pulse_us": ParameterValue(
                    LaunchConfiguration("close_pulse_us"), value_type=int),
                "dry_run": ParameterValue(
                    LaunchConfiguration("dry_run"), value_type=bool),
                "allow_gripper": ParameterValue(
                    LaunchConfiguration("allow_gripper"), value_type=bool),
            }],
        ),
        Node(
            package="dummy_driver",
            executable="grasp_node",
            name="dummy_grasp",
            output="screen",
            parameters=[{
                "target_topic": LaunchConfiguration("target_topic"),
                "allow_motion": ParameterValue(
                    LaunchConfiguration("allow_motion"), value_type=bool),
                "grasp_offset_m": ParameterValue(
                    LaunchConfiguration("grasp_offset_m"), value_type=float),
            }],
        ),
    ])
