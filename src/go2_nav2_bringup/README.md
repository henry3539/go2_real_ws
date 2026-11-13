# go2_nav2_bringup

This package starts only the non-composed Nav2 navigation servers needed for
`NavigateToPose`:

- `planner_server`
- `controller_server`
- `behavior_server`
- `bt_navigator`
- `lifecycle_manager_navigation`

`waypoint_follower` is intentionally not started. It is only required for the
separate `FollowWaypoints` API; the BT navigator already supports multi-pose
navigation. No map server, localization node, TF publisher, FAST-LIO2 process,
Unitree SDK process, or `go2_motion_bridge` process is started by this package.

## Configuration and frames

The launch file loads its robot-specific configuration from
`go2_nav2_config/config/nav2_params.yaml` and adds this package's auxiliary
parameters only for `bt_navigator` and `behavior_server`. It does not alter the
configuration package.

The supplied configuration expects these externally available frames and data:

```text
map -> camera_init -> body
/map                         nav_msgs/msg/OccupancyGrid
/go2/points_filtered          sensor_msgs/msg/PointCloud2
/Odometry                     nav_msgs/msg/Odometry
```

Accordingly, the global costmap uses `map`, the local costmap uses
`camera_init`, and both costmaps use `body` as the robot base frame. This
package publishes no TF transforms.

## Velocity isolation

The Humble `controller_server` publishes its command on the relative `cmd_vel`
name by default. This launch remaps it to the absolute topic `/cmd_vel_nav`.
The same remap is applied to `behavior_server` so recovery behavior velocities,
if produced, use the same isolated path. This package does **not** start
`go2_motion_bridge`, the Unitree SDK, or any other actuator interface; Nav2
commands therefore have no path to the real robot from this launch alone.

## Lifecycle

`lifecycle_manager_navigation` owns exactly the four started lifecycle nodes.
`autostart` defaults to `true`, which configures then activates them when the
launch is used. Set `autostart:=false` only for lifecycle debugging.

## Prerequisites

Before actual runtime use, start and validate the external map server,
localization source, FAST-LIO2/TF chain, and filtered-pointcloud source
separately. In particular, validate that `map -> camera_init -> body` is
connected and timestamp-valid. The package does not create substitutes for
missing transforms or data.
