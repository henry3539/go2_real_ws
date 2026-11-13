from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('cdr_tcp_bridge_server'), 'config', 'server.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='wifi',
                              description='wifi or ethernet'),
        DeclareLaunchArgument('config', default_value=default_config),
        Node(package='cdr_tcp_bridge_server', executable='cdr_tcp_bridge_server',
             name='cdr_tcp_bridge_server', output='screen',
             parameters=[LaunchConfiguration('config'),
                         {'mode': LaunchConfiguration('mode')}]),
    ])
