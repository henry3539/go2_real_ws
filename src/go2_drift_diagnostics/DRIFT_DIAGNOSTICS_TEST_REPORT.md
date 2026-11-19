# Drift Diagnostics V2 Test Report

Date: 2026-11-13

## Completed Local Tests

- Python syntax compilation for package and launch files.
- Local TF-only simulation: `lookup_transform("map", "camera_init", Time())` succeeds with a static transform; a missing `map -> body` query raises and is handled as an observable failure.
- TF statistics: successful sample, failed sample, and zero TF timestamp handling.
- Topic timing: timestamp backwards, duplicate stamp, and abnormal interval flags.
- Localization math: pose translation and quaternion rotation jump calculations.
- Bounded worker: a slow pending task causes immediate coalescing/drop, not callback blocking.
- V1-compatible offline analysis: a minimal legacy experiment with no V2 CSV files generates a report with explicit data insufficiency.

- `colcon build --packages-select go2_drift_diagnostics` succeeded.
- A short wired local launch generated all V2 CSV files, including independent TF failure rows, task runtime data, and no-data motion/ICP rows. With no `map`, `camera_init`, or `body` TF frames, the report correctly said data was insufficient rather than declaring ICP failure.
- Ctrl+C shutdown completed cleanly after explicit CSV writer wake-up; no diagnostic process remained. The local graph delivered Livox data, and Header Age warnings were retained as non-network-latency observations.
- A final seven-second smoke run received 105 topic rows and five runtime rows while emitting only two rate-limited Header Age events, confirming that raw evidence remains complete without per-message event-log pressure.
- V2 analysis generated the two TF charts, FAST-LIO motion charts, all-topic timing/frequency charts, runtime chart, navigation/event chart, and report. It also analyzed the existing V1 15-minute directory without relying on V1 SSH-derived clock offsets.

## Hardware Acceptance Still Required

No local test proves actual Go2 communication, LiDAR/IMU delivery, TF tree behavior, Bridge queues, Nav2 status, Bag replay, or localization quality. Before interpreting the 4-5 minute map movement issue, obtain a matched static and navigation run in both modes. Verify that remote chrony is available before making any cross-host timestamp comparison.
