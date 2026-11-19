"""Offline evidence-only analysis for both V1 and V2 experiment directories."""

import argparse
import csv
from collections import Counter
from pathlib import Path

from .common import percentile, read_yaml, safe_float


def rows(path):
    path = Path(path)
    if not path.exists():
        return []
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def numeric(data, name):
    return [(safe_float(row.get("timestamp")), safe_float(row.get(name))) for row in data
            if safe_float(row.get("timestamp")) is not None and safe_float(row.get(name)) is not None]


def group_numeric(data, group, field):
    result = {}
    for row in data:
        result.setdefault(row.get(group, "unknown"), []).append(row)
    return {name: numeric(values, field) for name, values in result.items()}


def plot(path, title, series, ylabel="", xlabel="Elapsed time (s)"):
    """Create a chart or an explicit no-data chart without inventing observations."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        figure, axis = plt.subplots(figsize=(10, 4.8))
        origin = min((x for values in series.values() for x, _ in values), default=0.0)
        nonempty = False
        for label, values in series.items():
            if values:
                axis.plot([x - origin for x, _ in values], [y for _, y in values], label=label)
                nonempty = True
        if nonempty:
            axis.legend(loc="best")
        else:
            axis.text(.5, .5, "Insufficient recorded data", ha="center", va="center", transform=axis.transAxes)
        axis.set(title=title, xlabel=xlabel, ylabel=ylabel)
        axis.grid(True, alpha=.3)
        figure.tight_layout()
        figure.savefig(path, dpi=150)
        plt.close(figure)
    except ImportError:
        Path(str(path) + ".txt").write_text("matplotlib is unavailable; chart not generated.\n", encoding="utf-8")


def plot_xy(path, title, data):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        points = [(safe_float(row.get("x")), safe_float(row.get("y"))) for row in data]
        points = [(x, y) for x, y in points if x is not None and y is not None]
        figure, axis = plt.subplots(figsize=(6, 6))
        if points:
            axis.plot([x for x, _ in points], [y for _, y in points])
            axis.set_aspect("equal", adjustable="datalim")
        else:
            axis.text(.5, .5, "Insufficient recorded data", ha="center", va="center", transform=axis.transAxes)
        axis.set(title=title, xlabel="X (m)", ylabel="Y (m)")
        axis.grid(True, alpha=.3)
        figure.tight_layout()
        figure.savefig(path, dpi=150)
        plt.close(figure)
    except ImportError:
        Path(str(path) + ".txt").write_text("matplotlib is unavailable; chart not generated.\n", encoding="utf-8")


def plot_timeline(path, events, navigation, started_at_unix=None):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        figure, axis = plt.subplots(figsize=(10, 4.8))
        module_y = {name: index for index, name in enumerate(sorted({row.get("module", "unknown") for row in events}))}
        for row in events:
            when = safe_float(row.get("elapsed_time"))
            if when is not None:
                axis.scatter(when, module_y.get(row.get("module", "unknown"), 0), marker="x", c="tab:red")
        for row in navigation:
            when = safe_float(row.get("timestamp"))
            if when is not None and started_at_unix is not None:
                axis.scatter(when - started_at_unix,
                             len(module_y), marker="o", c="tab:blue")
        axis.set(title="Navigation state and diagnostics event timeline", xlabel="Elapsed time (s)", ylabel="Module / navigation")
        axis.grid(True, alpha=.3)
        figure.tight_layout()
        figure.savefig(path, dpi=150)
        plt.close(figure)
    except ImportError:
        Path(str(path) + ".txt").write_text("matplotlib is unavailable; chart not generated.\n", encoding="utf-8")


def available(rows_):
    return [row for row in rows_ if row.get("available") in ("True", "true", "1")]


def rate_text(data, value_name="interval_s"):
    values = [value for _, value in numeric(data, value_name)]
    if not values:
        return None
    return f"P50 {percentile(values, .5):.4f}s, P95 {percentile(values, .95):.4f}s, max {max(values):.4f}s"


def analyze(experiment):
    experiment = Path(experiment).expanduser().resolve()
    analysis = experiment / "analysis"
    analysis.mkdir(exist_ok=True)
    metadata = read_yaml(experiment / "metadata.yaml") if (experiment / "metadata.yaml").exists() else {}
    communication, localization, system_dir = experiment / "communication", experiment / "localization", experiment / "system"
    topic, summary, clock = rows(communication / "topic_delay.csv"), rows(communication / "topic_summary.csv"), rows(communication / "clock.csv")
    dds, tcp = rows(communication / "dds.csv"), rows(communication / "tcp_bridge.csv")
    odom, icp_tf, fastlio_tf = rows(localization / "fastlio_odom.csv"), rows(localization / "icp_tf.csv"), rows(localization / "fastlio_tf.csv")
    tf_summary, global_pose, icp_pose = rows(localization / "tf_summary.csv"), rows(localization / "global_pose.csv"), rows(localization / "icp_pose.csv")
    motion, navigation, events = rows(localization / "motion_commands.csv"), rows(localization / "navigation_status.csv"), rows(localization / "events.csv")
    system, runtime = rows(system_dir / "system.csv"), rows(system_dir / "diagnostic_runtime.csv")
    by_topic = {}
    for row in topic:
        by_topic.setdefault(row.get("topic", "unknown"), []).append(row)

    plot(analysis / "topic_header_age.png", "Header age: receive time minus Header stamp, not network latency",
         {name: numeric(values, "header_age_s") for name, values in by_topic.items()}, "Header age (s)")
    plot(analysis / "topic_frequency.png", "Observed receive frequency", {name: numeric(values, "frequency_hz") for name, values in by_topic.items()}, "Hz")
    # Keep the established V1 chart names while giving them V2 semantics.
    plot(analysis / "communication_delay.png", "Header age: not pure network latency", {name: numeric(values, "header_age_s") for name, values in by_topic.items()}, "s")
    plot(analysis / "lidar_frequency.png", "LiDAR observed receive frequency", {"/livox/lidar": numeric(by_topic.get("/livox/lidar", []), "frequency_hz")}, "Hz")
    plot(analysis / "imu_frequency.png", "IMU observed receive frequency", {"/livox/imu": numeric(by_topic.get("/livox/imu", []), "frequency_hz")}, "Hz")
    plot(analysis / "fastlio_frequency.png", "FAST-LIO odometry frequency", {"/Odometry": [(stamp, 1 / interval) for stamp, interval in numeric(odom, "interval_s") if interval > 0]}, "Hz")
    plot_xy(analysis / "fastlio_trajectory.png", "FAST-LIO camera_init to body XY trajectory", odom)
    plot(analysis / "fastlio_pose_velocity.png", "FAST-LIO computed velocity and pose changes", {
        "linear speed m/s": numeric(odom, "computed_linear_speed_mps"), "angular speed rad/s": numeric(odom, "computed_angular_speed_radps"),
        "position delta m": numeric(odom, "position_delta_m"), "rotation delta rad": numeric(odom, "rotation_delta_rad")})
    plot(analysis / "motion_command_vs_fastlio.png", "Motion command versus FAST-LIO computed speed", {
        "FAST-LIO computed m/s": numeric(odom, "computed_linear_speed_mps"), "cmd_vel m/s": numeric(odom, "cmd_vel_linear_speed_mps"),
        "limited cmd_vel m/s": numeric(odom, "limited_cmd_vel_linear_speed_mps")}, "m/s")
    plot(analysis / "tf_map_to_camera_init.png", "ICP map to camera_init TF translation", {axis: numeric(available(icp_tf), axis) for axis in ("x", "y", "z")}, "m")
    plot(analysis / "tf_camera_init_to_body.png", "FAST-LIO camera_init to body TF translation", {axis: numeric(available(fastlio_tf), axis) for axis in ("x", "y", "z")}, "m")
    plot(analysis / "icp_transform.png", "ICP map to camera_init translation", {axis: numeric(available(icp_tf), axis) for axis in ("x", "y", "z")}, "m")
    plot_xy(analysis / "global_trajectory.png", "Global map to body XY trajectory", available(global_pose))
    plot(analysis / "icp_global_pose.png", "ICP localization pose translation", {axis: numeric(icp_pose, axis) for axis in ("x", "y", "z")}, "m")
    worker_drops = []
    for row in runtime:
        stamp = safe_float(row.get("timestamp"))
        if stamp is not None:
            worker_drops.append((stamp, sum(safe_float(row.get(name), 0.0) or 0.0 for name in ("clock_dropped", "communication_dropped", "system_dropped"))))
    plot(analysis / "diagnostic_runtime.png", "Diagnostics task time and drop counters", {
        "clock duration s": numeric(runtime, "clock_last_duration_s"), "communication duration s": numeric(runtime, "communication_last_duration_s"),
        "worker drops": worker_drops,
        "CSV drops": numeric(runtime, "csv_dropped")}, "seconds / count")
    plot(analysis / "system_performance.png", "System and diagnostics performance", {
        "system CPU %": numeric(system, "cpu_percent"), "diagnostic CPU %": numeric(system, "diagnostic_cpu_percent"),
        "memory %": numeric(system, "memory_percent")}, "%")
    plot(analysis / "tcp_send_queue.png", "TCP Bridge send queues", group_numeric(tcp, "side", "send_q"), "bytes")
    plot_timeline(analysis / "navigation_event_timeline.png", events, navigation, safe_float(metadata.get("started_at_unix")))

    event_types = Counter(row.get("event_type", "") for row in events)
    confirmed = []
    for event_type in ("odometry_position_jump", "odometry_rotation_jump", "icp_transform_jump", "icp_rotation_jump", "odometry_motion_mismatch"):
        if event_types[event_type]:
            confirmed.append(f"{event_type}: {event_types[event_type]} recorded event(s)")
    map_tf = available(icp_tf)
    local_tf = available(fastlio_tf)
    suspected = []
    if map_tf and local_tf:
        map_change = [value for _, value in numeric(map_tf, "translation_delta_m")]
        local_change = [value for _, value in numeric(local_tf, "translation_delta_m")]
        if map_change and local_change and percentile(map_change, .95) > percentile(local_change, .95):
            suspected.append("map->camera_init P95 translation change exceeds camera_init->body P95; inspect matched event timestamps before assigning cause")
    insufficient = []
    if not map_tf:
        insufficient.append("No successful map->camera_init TF samples; TF absence is not evidence of ICP failure")
    if not local_tf:
        insufficient.append("No successful camera_init->body TF samples")
    if not odom:
        insufficient.append("No /Odometry samples for FAST-LIO frequency, velocity, or jump analysis")
    if not motion:
        insufficient.append("No observed /cmd_vel or limited_cmd_vel samples to explain FAST-LIO motion")
    if not topic:
        insufficient.append("No sensor/point-cloud topic timing samples")
    remote_chrony = [row for row in clock if row.get("remote_chronyc_available") in ("True", "true", "1")]
    if clock and not remote_chrony:
        insufficient.append("Remote chrony tracking unavailable; cross-host network latency cannot be derived from Header Age")
    if not tf_summary:
        insufficient.append("TF summary CSV absent (V1 experiment or no V2 TF samples)")

    report = ["# Go2 Drift Diagnostics Report", "", f"Experiment: `{experiment}`", f"Mode: `{metadata.get('test_mode', 'unknown')}`", "",
              "## Interpretation Limits", "", "Header Age is receive time minus ROS Header stamp. It can include sensor acquisition, driver work, queueing, transport, and scheduling; it is not a measured network latency.",
              "SSH timing is not used as an inter-host clock offset. Only each host's chrony tracking state is reported.", "",
              "## Confirmed Observations", ""]
    report.extend(f"- {item}" for item in confirmed) if confirmed else report.append("- No configured jump or command-mismatch event was recorded.")
    report += ["", "## Suspected Relationships", ""]
    report.extend(f"- {item}" for item in suspected) if suspected else report.append("- No supported correlation is strong enough to assign a drift cause from this recording.")
    report += ["", "## Data Insufficient To Determine", ""]
    report.extend(f"- {item}" for item in insufficient) if insufficient else report.append("- Required V2 signal groups were present; inspect the aligned charts and event ordering.")
    report += ["", "## Frequency Summary", "", f"- FAST-LIO /Odometry interval: {rate_text(odom) or 'unavailable'}",
               f"- LiDAR interval: {rate_text(by_topic.get('/livox/lidar', [])) or 'unavailable'}",
               f"- IMU interval: {rate_text(by_topic.get('/livox/imu', [])) or 'unavailable'}", "", "## Event Timeline", ""]
    if events:
        report.append("| elapsed s | module | severity | event | description |\n|---:|---|---|---|---|")
        report.extend(f"| {row.get('elapsed_time', '')} | {row.get('module', '')} | {row.get('severity', '')} | {row.get('event_type', '')} | {row.get('description', '')} |" for row in events)
    else:
        report.append("No diagnostic events recorded.")
    (analysis / "report.md").write_text("\n".join(report) + "\n", encoding="utf-8")
    return analysis / "report.md"


def main(argv=None):
    parser = argparse.ArgumentParser(description="Analyze a go2_drift_diagnostics experiment")
    parser.add_argument("experiment")
    arguments = parser.parse_args(argv)
    print(analyze(arguments.experiment))


if __name__ == "__main__":
    main()
