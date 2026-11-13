"""Integrated launch entry point for real Go2 localization and navigation."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def _include(package_name, launch_file, condition, launch_arguments=None):
    package_share = get_package_share_directory(package_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(package_share, "launch", launch_file)),
        condition=IfCondition(condition),
        launch_arguments=(launch_arguments or {}).items(),
    )


def generate_launch_description():
    navigation_share = get_package_share_directory("go2_navigation")

    start_fast_lio = LaunchConfiguration("start_fast_lio")
    start_pointcloud_filter = LaunchConfiguration("start_pointcloud_filter")
    start_robot_description = LaunchConfiguration("start_robot_description")
    start_map_server = LaunchConfiguration("start_map_server")
    start_icp_localizer = LaunchConfiguration("start_icp_localizer")
    start_rviz = LaunchConfiguration("start_rviz")
    start_nav2 = LaunchConfiguration("start_nav2")
    start_motion_bridge = LaunchConfiguration("start_motion_bridge")
    map_yaml = LaunchConfiguration("map_yaml")
    min_in_place_angular_speed = LaunchConfiguration("min_in_place_angular_speed")

    declarations = [
        DeclareLaunchArgument(
            "map_yaml",
            default_value="/home/henry/go2_real_ws/maps/real_site/map_1.yaml",
            description="Absolute path of the Nav2 occupancy-map YAML file.",
        ),
        DeclareLaunchArgument("start_fast_lio", default_value="true"),
        DeclareLaunchArgument("start_pointcloud_filter", default_value="true"),
        DeclareLaunchArgument("start_robot_description", default_value="true"),
        DeclareLaunchArgument("start_map_server", default_value="true"),
        DeclareLaunchArgument("start_icp_localizer", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument(
            "start_nav2",
            default_value="false",
            description="Start Nav2 servers only after localization and TF are verified.",
        ),
        DeclareLaunchArgument(
            "start_motion_bridge",
            default_value="false",
            description="Start the sole ROS-to-Unitree motion bridge.",
        ),
        DeclareLaunchArgument("motion_dry_run", default_value="true"),
        DeclareLaunchArgument("enable_motion_output", default_value="false"),
        DeclareLaunchArgument(
            "min_in_place_angular_speed",
            default_value="0.15",
            description="Minimum nonzero angular speed for in-place rotation in rad/s.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=os.path.join(navigation_share, "rviz", "navigation.rviz"),
        ),
        DeclareLaunchArgument(
            "autostart",
            default_value="true",
            description="Autostart Nav2 lifecycle nodes when start_nav2 is enabled.",
        ),
    ]

    return LaunchDescription(declarations + [
        _include(
            "fast_lio", "mapping.launch.py", start_fast_lio,
            {"rviz": "false"},
        ),
        _include(
            "go2_pointcloud_filter", "pointcloud_filter.launch.py",
            start_pointcloud_filter,
        ),
        _include(
            "go2_robot_description", "robot_description.launch.py",
            start_robot_description,
            {"rviz": "false", "publish_nominal_mid360_tf": "false"},
        ),
        _include(
            "go2_map_server", "map_server.launch.py", start_map_server,
            {"map_yaml": map_yaml},
        ),
        GroupAction(
            condition=IfCondition(start_icp_localizer),
            actions=[
                SetRemap(src="/localization/map_cloud", dst="/cloud_pcd"),
                _include(
                    "go2_icp_localizer", "localization.launch.py", "true",
                ),
            ],
        ),
        _include(
            "go2_nav2_bringup", "nav2.launch.py", start_nav2,
            {"autostart": LaunchConfiguration("autostart")},
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="go2_navigation_rviz",
            output="screen",
            arguments=["-d", LaunchConfiguration("rviz_config")],
            parameters=[{"use_sim_time": False}],
            condition=IfCondition(start_rviz),
        ),
        Node(
            package="go2_motion_bridge",
            executable="go2_motion_bridge",
            name="go2_motion_bridge",
            output="screen",
            parameters=[{
                "dry_run": LaunchConfiguration("motion_dry_run"),
                "enable_motion_output": LaunchConfiguration("enable_motion_output"),
                "min_in_place_angular_speed": min_in_place_angular_speed,
            }],
            condition=IfCondition(start_motion_bridge),
        ),
    ])
