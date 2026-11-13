"""Publish the standalone Go2 body/MID-360S robot description only."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_directory = get_package_share_directory("go2_robot_description")
    model = os.path.join(share_directory, "urdf", "go2_mid360s.urdf.xacro")
    rviz_config = os.path.join(share_directory, "rviz", "robot_model.rviz")
    publish_nominal_mount = LaunchConfiguration("publish_nominal_mid360_tf")
    use_fake_joint_states = LaunchConfiguration("use_fake_joint_states")
    low_state_topic = LaunchConfiguration("low_state_topic")
    rviz = LaunchConfiguration("rviz")
    robot_description = ParameterValue(Command([
        "xacro ", model,
        " publish_nominal_mid360_tf:=", publish_nominal_mount,
    ]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            "publish_nominal_mid360_tf",
            default_value="true",
            description=(
                "Publish go2_internal_imu -> mid360_link using supplied official MID-360 "
                "nominal parameters; this MID360S installation is not yet measured."
            ),
        ),
        DeclareLaunchArgument(
            "use_fake_joint_states",
            default_value="false",
            description=(
                "Publish URDF default joint states for visualization. Set false to publish "
                "real Go2 motor feedback from LowState."
            ),
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Whether to launch RViz.",
        ),
        DeclareLaunchArgument(
            "low_state_topic",
            default_value="/lowstate",
            description="unitree_go/msg/LowState topic used when use_fake_joint_states is false.",
        ),
        LogInfo(msg=(
            "go2_robot_description publishes the complete Go2 model rooted at "
            "base_link, a zero body -> base_link transform, and the local "
            "go2_internal_imu -> mid360_link mount transform. It does not publish "
            "map/odom transforms."
        )),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="body_to_base_link_tf",
            output="screen",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "body", "--child-frame-id", "base_link",
            ],
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
            condition=IfCondition(use_fake_joint_states),
        ),
        Node(
            package="go2_robot_description",
            executable="go2_joint_state_bridge",
            name="go2_joint_state_bridge",
            output="screen",
            parameters=[{
                "low_state_topic": low_state_topic,
                "joint_states_topic": "/joint_states",
            }],
            condition=UnlessCondition(use_fake_joint_states),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": False,
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(rviz),
        ),
    ])
