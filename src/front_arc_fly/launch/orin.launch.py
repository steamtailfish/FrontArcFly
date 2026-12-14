from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('front_arc_fly'))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(share / 'config/orin_nx.yaml')),
        DeclareLaunchArgument('engine', default_value=str(Path.home() / '.cache/frontarc/frontarc.engine')),
        DeclareLaunchArgument('live', default_value='false', choices=['true', 'false']),
        Node(package='front_arc_fly', executable='frontarc_node.py', output='screen',
             parameters=[LaunchConfiguration('config'), {
                 'live': ParameterValue(LaunchConfiguration('live'), value_type=bool),
                 'engine': ParameterValue(LaunchConfiguration('engine'), value_type=str)}]),
        Node(package='front_arc_fly', executable='frontarc_view.py', output='screen',
             parameters=[LaunchConfiguration('config')]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', str(share / 'config/frontarc.rviz')]),
    ])
