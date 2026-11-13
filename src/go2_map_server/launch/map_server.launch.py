"""Launch the Nav2 map server and bring its lifecycle node to active."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from lifecycle_msgs.msg import Transition
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch.substitutions import LaunchConfiguration


MAP_YAML = "/home/henry/go2_real_ws/maps/real_site/map_1.yaml"


def generate_launch_description():
    """Start only map_server, then configure and activate it."""
    map_yaml = LaunchConfiguration("map_yaml")
    map_server = LifecycleNode(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        namespace="",
        output="screen",
        parameters=[{
            "yaml_filename": map_yaml,
            "frame_id": "map",
        }],
    )

    configure_map_server = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(map_server),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )
    activate_map_server = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(map_server),
            transition_id=Transition.TRANSITION_ACTIVATE,
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "map_yaml",
            default_value=MAP_YAML,
            description="Absolute path of the Nav2 occupancy-map YAML file.",
        ),
        map_server,
        RegisterEventHandler(
            OnProcessStart(
                target_action=map_server,
                on_start=[configure_map_server],
            )
        ),
        RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=map_server,
                start_state="configuring",
                goal_state="inactive",
                entities=[activate_map_server],
            )
        ),
    ])
