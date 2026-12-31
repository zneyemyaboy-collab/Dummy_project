"""默认只规划。模拟、只读观测与明确授权的执行互斥。"""

import os
from pathlib import Path
from xml.etree import ElementTree
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def _check(context):
    def active(name):
        return IfCondition(LaunchConfiguration(name)).evaluate(context)
    if active("fake_joints") and active("board"):
        raise RuntimeError("模拟状态和硬件互斥")
    if active("allow_motion") and not active("board"):
        raise RuntimeError("没有实机桥，禁止运动")
    if active("allow_gripper") and not active("allow_motion"):
        raise RuntimeError("夹爪需使用已授权的共享轨迹桥")
    return []


def _move_group(context, config):
    execute = IfCondition(LaunchConfiguration("allow_motion")).evaluate(context)
    params = config.to_dict()
    if not execute:
        # 仅登记模拟动作名，规划模式不暴露实际执行服务。
        controllers = params["moveit_simple_controller_manager"]
        controllers["controller_names"] = ["dummy_sim_controller"]
        controllers["dummy_sim_controller"] = controllers.pop("dummy_arm_controller")
        params["disable_capabilities"] = "move_group/MoveGroupExecuteTrajectoryAction"
    params.update({
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_manage_controllers": False,
        "allow_trajectory_execution": execute,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 2.5,
        "trajectory_execution.allowed_start_tolerance": 0.00872664626,
    })
    # Humble 2.5.10 上退出时插件可能先于回调卸载。只延长此进程内已安装插件的生命周期。
    env = {}
    package = "moveit_simple_controller_manager"
    prefix = Path(get_package_prefix(package))
    lib = prefix / "lib" / "libmoveit_simple_controller_manager.so"
    version = ElementTree.parse(prefix/"share"/package/"package.xml").findtext("version")
    if os.environ.get("ROS_DISTRO") == "humble" and version == "2.5.10" and lib.is_file():
        env["LD_PRELOAD"] = (str(lib)+" "+os.environ.get("LD_PRELOAD","")).strip()
    return [Node(package="moveit_ros_move_group",executable="move_group",
                 additional_env=env,output="screen",parameters=[params])]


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

        DeclareLaunchArgument("port", default_value="auto"),
        DeclareLaunchArgument("allow_gripper", default_value="false"),
        OpaqueFunction(function=_check),

        # world → base 的固定变换：RViz 打开时 move_group 还没发布也能定位
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["--frame-id", "world", "--child-frame-id", "base"],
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
                "port": LaunchConfiguration("port"),
                "with_gripper": ParameterValue(LaunchConfiguration("allow_gripper"),value_type=bool),
                "allow_gripper": ParameterValue(LaunchConfiguration("allow_gripper"),value_type=bool),
                "allow_motion": ParameterValue(
                    LaunchConfiguration("allow_motion"), value_type=bool),
            }],
            condition=IfCondition(LaunchConfiguration("board")),
        ),
        OpaqueFunction(function=_move_group, args=[moveit_config]),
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
