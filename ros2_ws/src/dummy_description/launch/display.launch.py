import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('dummy_description')
    urdf_path = os.path.join(share, 'urdf', 'dummy_v2_k230.urdf')
    rviz_path = os.path.join(share, 'rviz', 'display.rviz')

    with open(urdf_path, 'r', encoding='utf-8') as handle:
        robot_description = handle.read()

    declared = [
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start rviz2 (needs a display)'),
        DeclareLaunchArgument('joint_states', default_value='true',
                              description='Start joint_state_publisher (publishes the zero pose)'),
    ]

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen',
        condition=IfCondition(LaunchConfiguration('joint_states')),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_path],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(declared + [robot_state_publisher, joint_state_publisher, rviz])
