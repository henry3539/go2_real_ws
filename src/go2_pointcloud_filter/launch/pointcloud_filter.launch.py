"""Start only the standalone registered point-cloud filter."""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    package_share = get_package_share_directory('go2_pointcloud_filter')
    parameters = os.path.join(package_share, 'config', 'pointcloud_filter.yaml')
    return LaunchDescription([
        Node(
            package='go2_pointcloud_filter',
            executable='pointcloud_filter',
            name='go2_pointcloud_filter',
            output='screen',
            parameters=[parameters],
        ),
    ])
