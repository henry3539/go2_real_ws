# go2_nav2_config

Standalone Nav2 parameter package for real Go2 integration. This package only
installs configuration; it does not provide a navigation launch file or start
any nodes.

## Frames and topics

The real FAST-LIO2 source publishes `/Odometry` with
`header.frame_id: camera_init` and `child_frame_id: body`, and broadcasts the
same `camera_init -> body` transform. The real ICP localizer is configured to
publish `map -> camera_init` after it has initialized. Consequently, the
configured global costmap uses `map`, the rolling local costmap uses
`camera_init`, and both use `body` as `robot_base_frame`. The chain is only
available at runtime when FAST-LIO2 is publishing and ICP localization has
initialized. The robot-description model's `base_link` is not currently joined
to FAST-LIO2's `body`, so it is intentionally not used here.

The global costmap consumes the map server's `/map` (`nav_msgs/OccupancyGrid`)
through its static layer. The local obstacle layer marks from
`/go2/points_filtered` (`sensor_msgs/PointCloud2`), produced from FAST-LIO2's
current `/cloud_registered_body` scan. It is expressed in `body`; TF provides
the transform to the rolling costmap's `camera_init` frame and a robot-relative
observation origin. The point filter's `[-1, 2] m` height interval is therefore
relative to the body frame. The local obstacle layer marks and ray-clears these
observations within 3 m, enough to cover the diagonal of its 4 m square rolling
window with margin. Validate the filtered cloud, TF timestamps, and clearing
behavior on the live robot before relying on this layer.

## Initial values requiring robot validation

- The reference Go2 model specifies a `0.3762 m` trunk length, `0.0935 m`
  trunk width, hip offsets of `+/-0.1934 m` longitudinally and `+/-0.0465 m`
  laterally, and `0.02 m` foot collision radii. `robot_radius: 0.30 m` is a
  conservative initial circular envelope based on the body/leg model, not a
  measured swept footprint. Verify it against the physical robot in all gait
  postures before navigation.
- `max_vel_x: 0.25 m/s`, `max_vel_theta: 0.60 rad/s`, their acceleration limits,
  and the `10 Hz` controller frequency are cautious bring-up values, not
  verified robot limits. Confirm the installed locomotion interface accepts
  Nav2's `cmd_vel` and tune under a controlled test.
- `0.05 m` costmap resolution matches the generated occupancy map's resolution.
- The global obstacle layer is intentionally omitted; current-scan obstacle
  observations are used only by the local rolling costmap.

## Verified plugins

`nav2_navfn_planner/NavfnPlanner` and `dwb_core::DWBLocalPlanner` are used by the
reference Humble configuration and are installed in the target ROS 2 Humble
environment. Costmap plugins use the installed Nav2 `StaticLayer`,
`ObstacleLayer`, and `InflationLayer` identifiers.

The controller uses Humble's installed `nav2_controller::PoseProgressChecker`:
translation of `0.08 m` or rotation of `0.20 rad` counts as progress, while the
20 s movement allowance remains in force. This allows intentional in-place
turns without removing the stalled-robot timeout.
