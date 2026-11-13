# Go2 Drift Diagnostics

`go2_drift_diagnostics` is a standalone ROS 2 Humble, read-only experiment recorder for separating time synchronization, communication, FAST-LIO2 local odometry, ICP global correction, and host performance evidence. It does not publish motion commands, alter DDS/network settings, start/stop navigation, FAST-LIO2, ICP, or either TCP bridge.

## Build

```bash
cd ~/go2_real_ws
colcon build --packages-select go2_drift_diagnostics
source install/setup.bash
```

## Run

Start the existing robot and localization stack manually. For wireless, first run `go2_wifi` in this terminal and manually start the existing bridge server and client. The diagnostics tool never does that for you.

```bash
ros2 launch go2_drift_diagnostics diagnostics.launch.py test_mode:=wired
ros2 launch go2_drift_diagnostics diagnostics.launch.py test_mode:=wireless
```

Optionally select a copied configuration without modifying the installed default:

```bash
ros2 launch go2_drift_diagnostics diagnostics.launch.py test_mode:=wireless config:=/path/to/diagnostics.yaml
```

Use Ctrl+C to stop. The recorder sends SIGINT to a running `ros2 bag record` process and waits for it to flush before closing CSV files.

## Configuration and safety

The [configuration](config/diagnostics.yaml) contains interfaces, IP addresses, bounded SSH timeouts, thresholds, output path, and optional Bag behavior. It intentionally has no password field. Remote observations use `ssh -o BatchMode=yes`; configure public-key authentication beforehand or the remote fields will be marked unavailable while local recording continues.

`bag_enabled` defaults to `false`. When enabled, only discovered topics are recorded and the command uses optional size splitting. A free-space threshold prevents a new bag from starting. The tool does not create a bag when none of its allowed topics exists.

## Data

Each run creates `~/go2_drift_logs/{wired|wireless}_YYYYMMDD_HHMMSS/` with `metadata.yaml`, raw communication CSVs, localization CSVs/events, system CSVs, an optional `rosbag/`, and generated `analysis/` artifacts. Wired runs contain `dds.csv`; wireless runs contain `tcp_bridge.csv`.

`header_age_s` is the difference between receive time and ROS header stamp. It is not a pure network latency: sensor sampling, driver processing, bridge queueing, transmission and callback scheduling may all contribute. `corrected_reference_age_s` is written only when the measured machine offset is within the configured reliability threshold. Clock NTP offsets and the actual inter-machine SSH time observation are recorded separately.

## Analyze

```bash
ros2 run go2_drift_diagnostics analyze_experiment ~/go2_drift_logs/wireless_YYYYMMDD_HHMMSS
ros2 run go2_drift_diagnostics compare_experiments ~/go2_drift_logs/wired_* ~/go2_drift_logs/wireless_*
```

The generated `analysis/report.md` only makes claims from recorded values. Missing topic, TF, SSH, or system interfaces are stated as insufficient data. The charts are generated with `matplotlib` when available; otherwise sidecar text documents the missing chart dependency.

## Known observability limits

- DDS packet loss is not inferred or fabricated: the wired monitor records interface counters, ping, environment and read-only node probes only.
- Port `5558` is monitored as the existing bridge's LowState channel, based on its current client/server configuration.
- Existing ICP exposes `map -> camera_init` TF and pose/cloud outputs. It does not currently export RMSE, fitness, inlier count, or match-failure reason, so those fields are intentionally not invented.
- ROS graph discovery and receipt of a message are separate evidence. A topic's presence alone is never reported as successful transport.
