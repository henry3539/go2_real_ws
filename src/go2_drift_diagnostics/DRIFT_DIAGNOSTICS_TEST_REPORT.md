# Drift Diagnostics Test Report

Date: 2026-11-11

The development host had ROS 2 Humble and CycloneDDS configured. `enp7s0` and `wlx6c1ff7f7e937` were DOWN during implementation, so no physical Go2, bridge, remote SSH, live TF, or Bag traffic was exercised. No existing navigation or motion process was started.

Completed local checks:

- Python syntax compilation for package and launch files.
- Unit coverage for chrony unit normalization, percentile calculation, and TCP `ss` parsing.
- Package-only `colcon build --packages-select go2_drift_diagnostics` succeeded.
- Wireless and wired launch smoke tests ran for approximately six seconds each. Wireless created `tcp_bridge.csv` but not `dds.csv`; wired created `dds.csv` but not `tcp_bridge.csv`.
- The unavailable wireless SSH endpoint was recorded as a clock warning while CSV collection continued. Ctrl+C shut both tests down cleanly.
- A 15-minute wired, no-motion continuous run completed with 900 `system.csv` samples and a clean `experiment_stopped` event. The diagnostics process RSS ranged from 53,248,000 to 54,706,176 bytes; the experiment directory was 774,014 bytes at shutdown. The wired interface and remote endpoint were intentionally unavailable, so DDS/SSH warnings were expected and do not test live transport.
- `analyze_experiment` successfully generated all requested analysis artifact names and an evidence-only report for the continuous-run directory.

Hardware acceptance remains required before relying on diagnosis results: run one static wired and one static wireless capture, confirm public-key SSH if remote telemetry is required, then conduct matched movement experiments. The tool is designed to keep operating when a topic, SSH, bridge connection, or TF is missing; such absence is evidence in CSV/events, not a result about root cause.

Not exercised because the robot/network stack was unavailable: live LiDAR/IMU and CustomMsg timestamp validation, live TF composition, actual bridge queue metrics, Bag recording/replay, and physical cross-host CycloneDDS discovery. These remain the on-robot acceptance checks, not simulated pass claims.
