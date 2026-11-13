# go2_navigation

Integrated real-robot entry point for FAST-LIO2, filtering, robot description,
the 2D map server, ICP localization, RViz, optional Nav2, and the optional Go2
motion bridge. The MID-360S Livox driver remains an independent prerequisite.

```bash
source /opt/ros/humble/setup.bash
source /home/henry/go2_real_ws/install/setup.bash
ros2 launch go2_navigation navigation.launch.py
```

By default this starts FAST-LIO2 (`rviz:=false`), point-cloud filtering, robot
description (`rviz:=false`), the 2D map server, ICP localization, and the
navigation RViz configuration. Nav2 and the motion bridge default to off. No
navigation goal is sent automatically. FAST-LIO2 expects the MID-360S driver to
already publish `/livox/lidar` and `/livox/imu`. The unmeasured nominal sensor
mount transform in the robot description is disabled by this integrated launch.

Each module can be independently disabled, for example:

```bash
ros2 launch go2_navigation navigation.launch.py start_fast_lio:=false
ros2 launch go2_navigation navigation.launch.py map_yaml:=/absolute/path/map.yaml
ros2 launch go2_navigation navigation.launch.py start_pointcloud_filter:=false
ros2 launch go2_navigation navigation.launch.py start_robot_description:=false
ros2 launch go2_navigation navigation.launch.py start_map_server:=false
ros2 launch go2_navigation navigation.launch.py start_icp_localizer:=false
ros2 launch go2_navigation navigation.launch.py start_rviz:=false
```

Only start Nav2 after validating localization, TF and sensor data:

```bash
ros2 launch go2_navigation navigation.launch.py start_nav2:=true
```

The bridge is a separate opt-in. It remains in dry-run mode unless both safety
parameters are explicitly opened; real output is possible only when all three
arguments are explicitly supplied as shown here. Do not use this command for
offline checks:

```bash
ros2 launch go2_navigation navigation.launch.py \
  start_motion_bridge:=true motion_dry_run:=false enable_motion_output:=true \
  min_in_place_angular_speed:=0.15
```

RViz uses `map` as its fixed frame, so SetInitialPose publishes a
`PoseWithCovarianceStamped` on `/initialpose` in the map frame. ICP converts
that map-frame body pose to `map -> camera_init` using the latest FAST-LIO
`/Odometry` pose; it rejects an initial pose whose frame is not `map`. The ICP
map cloud is scoped-remapped from `/localization/map_cloud` to `/cloud_pcd` by
this launch. The 2D occupancy map is independently served on `/map`.

Before enabling Nav2, check:

```bash
ros2 topic info -v /map
ros2 topic info -v /initialpose
ros2 topic info -v /cloud_pcd
ros2 topic info -v /Odometry
ros2 run tf2_ros tf2_echo map camera_init
ros2 run tf2_ros tf2_echo camera_init body
```

Before any real motion output, additionally verify that exactly one bridge is
running, `/cmd_vel_nav` is the intended Nav2 output, the teleop ownership
behavior is understood, the robot is in a safe posture, and an independent
emergency stop is available. `/api/sport/request` publication is not proof that
the robot accepted or executed a request.
