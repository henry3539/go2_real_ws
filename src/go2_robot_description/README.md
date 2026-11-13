# Go2 Robot Description

This package supplies the complete reference Go2 body/leg visual and kinematic
model, rooted at the reference model's `base_link`, plus a fixed
`go2_internal_imu -> mid360_link` transform. The transform uses the MID-360
nominal installation parameters supplied for this task.

The Go2 leg Xacro and meshes are migrated from the reference package during
this package's CMake install step; the installed package contains all meshes
needed by RViz. Its reference MID-360 mount is not reused for calibration: its own
configuration calls it an approximate simulation-mesh fit rather than a
measured hardware calibration.

The launch starts `joint_state_publisher`, `robot_state_publisher`, and RViz2
with the RobotModel display by default. `use_fake_joint_states:=true` publishes
static URDF defaults only and does not control robot motion.

Set `use_fake_joint_states:=false` to start the package's read-only
`go2_joint_state_bridge` instead. It subscribes to
`unitree_go/msg/LowState` on `/lowstate` by default and publishes the first 12
motor positions, velocities, and estimated torques to `/joint_states`. The
mapping follows the official Go2 motor ordering:

| LowState motor indices | Current URDF joints |
| --- | --- |
| 0, 1, 2 (FR hip, thigh, calf) | `rf_hip_joint`, `rf_upper_leg_joint`, `rf_lower_leg_joint` |
| 3, 4, 5 (FL hip, thigh, calf) | `lf_hip_joint`, `lf_upper_leg_joint`, `lf_lower_leg_joint` |
| 6, 7, 8 (RR hip, thigh, calf) | `rh_hip_joint`, `rh_upper_leg_joint`, `rh_lower_leg_joint` |
| 9, 10, 11 (RL hip, thigh, calf) | `lh_hip_joint`, `lh_upper_leg_joint`, `lh_lower_leg_joint` |

The Unitree ROS 2 `unitree_go` interface must be sourced and a compatible
LowState publisher must already be available; use `ros2 topic list -t` to
confirm its actual topic and pass `low_state_topic:=<topic>` when it differs
from `/lowstate`. The bridge sends no commands.
The launch publishes a zero `body -> base_link` static transform, joining the
model root to FAST-LIO2's `camera_init -> body` tree without changing the
MID-360S mounting transform. This package does not run Gazebo, Nav2, motion
control, or FAST-LIO2. It must not be used to alter FAST-LIO2 `extrinsic_T` or
`extrinsic_R`, which are distinct LiDAR-to-IMU calibration inputs. In
particular, FAST-LIO's `body` must not be joined to `go2_internal_imu` until
their physical relationship is measured.
