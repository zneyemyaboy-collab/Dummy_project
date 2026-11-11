import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context, *args, **kwargs):
    share = get_package_share_directory('dummy_description')
    urdf_name = LaunchConfiguration('urdf').perform(context)
    urdf_path = os.path.join(share, 'urdf', urdf_name)
    rviz_path = os.path.join(share, 'rviz', 'display.rviz')

    with open(urdf_path, 'r', encoding='utf-8') as handle:
        robot_description = handle.read()

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            output='screen',
            condition=IfCondition(LaunchConfiguration('joint_states')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', rviz_path],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ]
    return nodes


def generate_launch_description():
    declared = [
        DeclareLaunchArgument('urdf', default_value='dummy_v2b_k230.urdf',
                              description='urdf/ 下的文件名；外壳件版本是 dummy_v2_k230.urdf'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start rviz2 (needs a display)'),
        DeclareLaunchArgument('joint_states', default_value='true',
                              description='Start joint_state_publisher (publishes the zero pose)'),
    ]
    return LaunchDescription(declared + [OpaqueFunction(function=_launch)])
