"""Start only the standalone ICP localizer; FAST-LIO2 must already be running."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory("go2_icp_localizer"),
        "config",
        "localization.yaml",
    )

    return LaunchDescription([
        Node(
            package="go2_icp_localizer",
            executable="pcd_icp_localizer",
            name="pcd_icp_localizer",
            output="screen",
            parameters=[config_file],
        ),
    ])
