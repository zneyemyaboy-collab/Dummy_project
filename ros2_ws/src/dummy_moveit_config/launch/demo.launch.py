"""MoveIt 2 demo： robot_state_publisher + move_group（可选 RViz / 假关节状态）。

真机用法：
  ros2 launch dummy_driver board.launch.py            # /joint_states ← 真机
  ros2 launch dummy_moveit_config demo.launch.py      # 只规划，rviz:=true 看画面

离线预览（没有硬件时）：
  ros2 launch dummy_moveit_config demo.launch.py fake_joints:=true rviz:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    moveit_config = (
        MoveItConfigsBuilder("dummy_v2_k230", package_name="dummy_moveit_config")
        .to_moveit_configs()
    )

    rviz_config = PathJoinSubstitution(
        [FindPackageShare("dummy_description"), "rviz", "display.rviz"])

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false",
                              description="是否启动 RViz"),
        DeclareLaunchArgument("fake_joints", default_value="false",
                              description="没有真机时用假关节状态"),
        DeclareLaunchArgument("board", default_value="false",
                              description="启动真机轨迹桥（/joint_states + FollowJointTrajectory）"),
        DeclareLaunchArgument("allow_motion", default_value="false",
                              description="board:=true 时是否真的允许动臂"),

        # world → base 的固定变换：RViz 打开时 move_group 还没发布也能定位
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["0", "0", "0", "0", "0", "0", "world", "base"],
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[moveit_config.robot_description],
        ),
        Node(
            package="dummy_driver",
            executable="fake_joint_states",
            output="screen",
            condition=IfCondition(LaunchConfiguration("fake_joints")),
        ),
        Node(
            package="dummy_driver",
            executable="trajectory_bridge",
            output="screen",
            parameters=[{
                "dry_run": False,
                "allow_motion": ParameterValue(
                    LaunchConfiguration("allow_motion"), value_type=bool),
            }],
            condition=IfCondition(LaunchConfiguration("board")),
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                # PC 侧 20 Hz 喂流式接口，实际节奏比 MoveIt 的时间轴慢；
                # 放宽执行时长上限，否则会在轨迹跑完前被判 TIMED_OUT
                {
                    "trajectory_execution.allowed_execution_duration_scaling": 3.0,
                    "trajectory_execution.allowed_goal_duration_margin": 2.0,
                    "trajectory_execution.allowed_start_tolerance": 0.05,
                },
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("rviz")),
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                moveit_config.planning_pipelines,
                moveit_config.joint_limits,
            ],
        ),
    ])
