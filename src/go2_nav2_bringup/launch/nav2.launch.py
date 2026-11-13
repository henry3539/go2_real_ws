"""Launch only the Nav2 navigation servers for the Go2 real-robot workspace.

Map serving, localization, TF, FAST-LIO2, the Unitree SDK, and the motion
bridge are intentionally external prerequisites and are not launched here.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Create a non-composed Nav2 navigation bringup description."""
    nav2_params = os.path.join(
        get_package_share_directory("go2_nav2_config"), "config", "nav2_params.yaml"
    )
    auxiliary_params = os.path.join(
        get_package_share_directory("go2_nav2_bringup"),
        "config",
        "nav2_auxiliary_params.yaml",
    )
    autostart = LaunchConfiguration("autostart")

    # The same convention is used by the Humble nav2_bringup navigation launch.
    tf_remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    velocity_remapping = [("cmd_vel", "/cmd_vel_nav")]
    common_parameters = [nav2_params, auxiliary_params]

    lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            "autostart",
            default_value="true",
            description="Configure and activate the listed Nav2 lifecycle nodes automatically.",
        ),
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=common_parameters,
            remappings=tf_remappings + velocity_remapping,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=common_parameters,
            remappings=tf_remappings,
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=common_parameters,
            remappings=tf_remappings + velocity_remapping,
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=common_parameters,
            remappings=tf_remappings,
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "autostart": autostart,
                "node_names": lifecycle_nodes,
            }],
        ),
    ])
