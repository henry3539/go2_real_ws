# Drift Diagnostics V2 Design

## Safety Boundary

The package subscribes, queries TF, reads system files, and runs bounded read-only commands. It contains no ROS publisher, action client, service client, parameter setter, network configuration command, time setter, or robot-control call. Its only child process remains the optional `ros2 bag record` process that it owns.

## TF Evidence

Each one-second sample requests the latest available data using `lookup_transform(target, source, Time())`:

| CSV | Edge | Meaning |
|---|---|---|
| `icp_tf.csv` | `map -> camera_init` | ICP global correction edge |
| `fastlio_tf.csv` | `camera_init -> body` | FAST-LIO local odometry edge |
| `global_pose.csv` | `map -> body` | Read-only composed tree observation |

The two primary edges are independent. Every row records laptop sample time, ROS sample time, TF header stamp, zero-stamp state, TF data age, pose, adjacent change, success/failure and reason. `tf_summary.csv` provides success rate, update rate and age distribution. A lookup failure is not emitted as an ICP failure event.

## Time and Topic Semantics

`clock.csv` records laptop and remote chrony state independently. SSH cannot measure a one-way clock offset, so V2 removed V1 `interhost_offset_s` and `corrected_reference_age_s` semantics.

Topic Header Age is only `receive_time - header_stamp`. Topic rows identify laptop Unix realtime, unknown ROS Header clock origin, zero stamps, duplicate stamps, timestamp reversal, and local callback processing duration. No field is named network latency.

## Motion and ICP Interfaces

At runtime the manager discovers and safely subscribes only to supported existing topics: Twist commands, Nav2 action status, ICP pose, and the pre-existing topic-timing set. `/Odometry` is always read as FAST-LIO's configured real topic. Pose-derived speed is compared with the latest observed command only as a diagnostic mismatch indicator. Current ICP source logs RMSE/inliers but does not publish an interface; V2 records that absence rather than fabricating values.

## Load Control

ROS callbacks enqueue bounded CSV rows and return. Each CSV has a bounded batch writer thread. Slow clock, communication and system tasks use separate single-worker queues with coalescing: one slow SSH task cannot accumulate multiple future samples or block subscription callbacks. `diagnostic_runtime.csv` records queue state, drops, duration, writer pressure, and received message counts. System data includes diagnostics RSS and CPU.
