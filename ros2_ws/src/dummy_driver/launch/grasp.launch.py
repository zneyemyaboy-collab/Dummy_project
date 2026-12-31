"""模拟夹爪单独运行。真机夹爪由轨迹桥共享串口，此处只启动抓取客户端。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _validate(context):
    def active(name):
        return IfCondition(LaunchConfiguration(name)).evaluate(context)
    if active('dry_run') and active('allow_gripper'):
        raise RuntimeError("模拟模式不能开启真夹爪")
    if not active('dry_run') and active('allow_motion') and not active('allow_gripper'):
        raise RuntimeError("实机抓取需单独同意夹爪，服务由同一轨迹桥提供")
    sim = active("dry_run")
    prefix = "dummy_sim_controller" if sim else "dummy_arm_controller"
    return [Node(package="dummy_driver", executable="grasp_node", name="dummy_grasp",
                 output="screen",parameters=[{
                     "target_topic": LaunchConfiguration("target_topic"),
                     "action_name": prefix+"/follow_joint_trajectory",
                     "gripper_service": "/dummy_sim/gripper/close" if sim else "/gripper/close",
                     "allow_motion": ParameterValue(LaunchConfiguration("allow_motion"),value_type=bool),
                     "grasp_offset_m": ParameterValue(LaunchConfiguration("grasp_offset_m"),value_type=float),
                 }])]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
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
        Node(package="dummy_driver", executable="gripper_node", namespace="dummy_sim",
             condition=IfCondition(LaunchConfiguration("dry_run")),
             parameters=[{"dry_run":True,"allow_gripper":False}]),
        OpaqueFunction(function=_validate),
    ])
