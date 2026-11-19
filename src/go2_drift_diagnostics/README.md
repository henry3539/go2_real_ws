# Go2 Drift Diagnostics V2

`go2_drift_diagnostics` is a ROS 2 Humble, read-only recorder for diagnosing map rotation or translation during Go2 autonomous navigation. It never publishes motion commands, starts Nav2, changes ROS parameters, modifies DDS/network/time configuration, or controls the robot.

## Build and Run

```bash
cd ~/go2_real_ws
colcon build --packages-select go2_drift_diagnostics
source install/setup.bash

ros2 launch go2_drift_diagnostics diagnostics.launch.py test_mode:=wired
# or, after the user has run go2_wifi and manually started the existing bridges:
ros2 launch go2_drift_diagnostics diagnostics.launch.py test_mode:=wireless
```

The launch command only starts the diagnostic node. It does not start FAST-LIO, ICP, Nav2, RViz, bridge processes, or a motion bridge.

## V2 Measurements

- `icp_tf.csv`: latest available `map -> camera_init` TF from `lookup_transform(..., Time())`.
- `fastlio_tf.csv`: independently sampled latest `camera_init -> body` TF.
- `tf_summary.csv`: per-edge success/failure count, success rate, TF update rate, and data-age max/P50/P95.
- `fastlio_odom.csv`: FAST-LIO pose, published twist, computed pose-derived linear/angular speed, motion command comparison, and jump/mismatch flags.
- `motion_commands.csv`: runtime-discovered `/cmd_vel` and `/go2/motion_bridge/limited_cmd_vel` Twist samples.
- `navigation_status.csv`: runtime-discovered Nav2 `NavigateToPose` action status, if the status topic exists.
- `icp_pose.csv`: `/localization/pose` data when the existing ICP publisher is present.
- `icp_quality_interface.csv`: evidence that RMSE/fitness/inlier quality topics were or were not actually published. The current ICP node does not publish one, so no quality value is fabricated.
- `topic_delay.csv`: Header stamp, laptop receipt time, Header Age, duplicate/backward timestamps, interval, callback processing time, and explicit clock-basis fields.
- `diagnostic_runtime.csv`: slow-task duration, bounded worker state/drop count, CSV queue state/drop count, and observed message counts.

All CSV time columns identify their time basis. `header_age_s` means **laptop receive time minus ROS Header stamp**. It is not network latency and may include acquisition, sensor driver, bridge queueing, transport, and scheduling. V2 never derives a cross-host offset from SSH timing and never calculates a corrected network delay from an uncalibrated clock.

Remote clock observations record each host's `chronyc tracking` fields independently. When password-free SSH or remote chrony is unavailable, the CSV marks it unavailable and the rest of diagnostics continues.

## Bag Recording

Bag recording remains disabled by default. Set `recording.bag_enabled: true` in a copied configuration only when desired. The recorder includes only real, discovered allowed topics, checks free disk space, manages only the bag process it starts, and flushes it on Ctrl+C.

## Analyze

```bash
ros2 run go2_drift_diagnostics analyze_experiment ~/go2_drift_logs/wired_YYYYMMDD_HHMMSS
ros2 run go2_drift_diagnostics compare_experiments ~/go2_drift_logs/wired_* ~/go2_drift_logs/wireless_*
```

Analysis supports V1 experiment directories with missing V2 files. It generates explicit no-data charts and says "Data Insufficient" rather than inferring a root cause. V2 adds two TF-edge charts, FAST-LIO velocity/jump and command comparison charts, all-topic Header Age/frequency charts, runtime task health, and navigation/event timeline charts.

## Limits

- A failed TF lookup is a failed observation, not an ICP failure verdict.
- A changed `map -> camera_init` transform is a correction observation, not by itself proof of drift.
- A FAST-LIO pose change without matched motion/route/scene context is not by itself proof of drift.
- DDS packet loss and ICP RMSE are never inferred when their interfaces are absent.
- SSH uses `BatchMode=yes`; no password is stored, prompted for, or logged.
