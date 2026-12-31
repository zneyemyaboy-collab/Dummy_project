"""回放或只读镜像，TF 和状态均与执行话题隔离。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _nodes(context):
    live = IfCondition(LaunchConfiguration('live')).evaluate(context)
    ns = 'dummy_observe' if live else 'dummy_replay'
    desc = Path(share('dummy_description'))
    record = str(Path(share('dummy_driver'))/'data'/'rest_record.json')
    urdf = (desc/'urdf'/'dummy_v2b_k230.urdf').read_text(encoding='utf8')
    remaps = [('/tf','/'+ns+'/tf'),('/tf_static','/'+ns+'/tf_static')]
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=ns, output='screen', remappings=remaps,
             parameters=[{'robot_description':urdf,'publish_frequency':100.0}]),
        Node(package='dummy_driver', executable='observe_ref', output='screen',
             condition=IfCondition('false' if live else 'true'),
             parameters=[{'record':record,
                          'speed':ParameterValue(LaunchConfiguration('speed'),value_type=float),
                          'loop':ParameterValue(LaunchConfiguration('loop'),value_type=bool)}]),
        Node(package='rviz2', executable='rviz2', namespace=ns, sigterm_timeout='15',
             remappings=remaps+[('/robot_description','/'+ns+'/robot_description')],
             parameters=[{'robot_description':urdf}],
             arguments=['-d',str(desc/'rviz'/'observed.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('loop', default_value='false'),
        DeclareLaunchArgument('speed', default_value='1.0'),
        DeclareLaunchArgument('live',default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
