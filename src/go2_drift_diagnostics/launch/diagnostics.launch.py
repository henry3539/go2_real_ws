import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("go2_drift_diagnostics"), "config", "diagnostics.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("test_mode", default_value="wireless", description="wired or wireless"),
        DeclareLaunchArgument("config", default_value=config),
        Node(package="go2_drift_diagnostics", executable="diagnostic_manager",
             name="go2_drift_diagnostics", output="screen",
             parameters=[{"config_file": LaunchConfiguration("config"), "test_mode": LaunchConfiguration("test_mode")}]),
    ])
