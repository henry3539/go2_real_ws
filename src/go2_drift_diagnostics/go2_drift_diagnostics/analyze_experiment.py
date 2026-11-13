"""Offline, evidence-only analysis of one diagnostics experiment directory."""

import argparse
import csv
from pathlib import Path

from .common import percentile, read_yaml, safe_float


def rows(path):
    if not path.exists():
        return []
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def numeric(data, name):
    return [(safe_float(row.get("timestamp")), safe_float(row.get(name))) for row in data if safe_float(row.get("timestamp")) is not None and safe_float(row.get(name)) is not None]


def plot(path, title, series, xlabel="Elapsed time (s)"):
    """Always leave an artifact; a no-data chart is explicit rather than speculative."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        figure, axis = plt.subplots(figsize=(9, 4.5))
        nonempty = False
        origin = min((x for values in series.values() for x, _ in values), default=0.0)
        for label, values in series.items():
            if values:
                axis.plot([x - origin for x, _ in values], [y for _, y in values], label=label)
                nonempty = True
        if nonempty:
            axis.legend()
        else:
            axis.text(.5, .5, "Insufficient recorded data", ha="center", va="center", transform=axis.transAxes)
        axis.set(title=title, xlabel=xlabel)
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


def judgement(condition, yes, no="Unable to determine: missing relevant data or interface."):
    return yes if condition else no


def analyze(experiment):
    experiment = Path(experiment).expanduser().resolve()
    analysis = experiment / "analysis"
    analysis.mkdir(exist_ok=True)
    metadata = read_yaml(experiment / "metadata.yaml") if (experiment / "metadata.yaml").exists() else {}
    topic = rows(experiment / "communication" / "topic_delay.csv")
    topic_summary = rows(experiment / "communication" / "topic_summary.csv")
    clock = rows(experiment / "communication" / "clock.csv")
    dds = rows(experiment / "communication" / "dds.csv")
    tcp = rows(experiment / "communication" / "tcp_bridge.csv")
    odom = rows(experiment / "localization" / "fastlio_odom.csv")
    icp = rows(experiment / "localization" / "icp_tf.csv")
    global_pose = rows(experiment / "localization" / "global_pose.csv")
    system = rows(experiment / "system" / "system.csv")
    events = rows(experiment / "localization" / "events.csv")

    by_topic = {}
    for row in topic:
        by_topic.setdefault(row.get("topic", ""), []).append(row)
    plot(analysis / "communication_delay.png", "Header age (not pure network latency)", {
        name: numeric(values, "corrected_reference_age_s") or numeric(values, "header_age_s") for name, values in by_topic.items()})
    plot(analysis / "lidar_frequency.png", "LiDAR receive frequency", {"/livox/lidar": numeric(by_topic.get("/livox/lidar", []), "frequency_hz")})
    plot(analysis / "imu_frequency.png", "IMU receive frequency", {"/livox/imu": numeric(by_topic.get("/livox/imu", []), "frequency_hz")})
    plot_xy(analysis / "fastlio_trajectory.png", "FAST-LIO XY trajectory", odom)
    plot(analysis / "fastlio_frequency.png", "FAST-LIO receive frequency", {"frequency": [(timestamp, 1 / value) for timestamp, value in numeric(odom, "interval_s") if value > 0]})
    plot(analysis / "icp_transform.png", "ICP map to camera_init translation", {axis: numeric(icp, axis) for axis in ("x", "y", "z")})
    plot_xy(analysis / "global_trajectory.png", "Global XY trajectory", [row for row in global_pose if row.get("available") == "True"])
    plot(analysis / "tcp_send_queue.png", "TCP Bridge send queues", {row.get("side", "unknown"): numeric([item for item in tcp if item.get("side") == row.get("side")], "send_q") for row in tcp})
    plot(analysis / "system_performance.png", "System performance", {"cpu %": numeric(system, "cpu_percent"), "memory %": numeric(system, "memory_percent"), "disk write B/s": numeric(system, "disk_write_bytes_per_s")})

    clock_offsets = [abs(value) for _, value in numeric(clock, "interhost_offset_s")]
    lidar_age = [value for _, value in numeric(by_topic.get("/livox/lidar", []), "header_age_s")]
    imu_gaps = [value for _, value in numeric(by_topic.get("/livox/imu", []), "interval_s")]
    odom_gaps = [value for _, value in numeric(odom, "interval_s")]
    tcp_queues = [value for _, value in numeric(tcp, "send_q")]
    cpu = [value for _, value in numeric(system, "cpu_percent")]
    available_icp = [row for row in icp if row.get("available") == "True"]
    available_global = [row for row in global_pose if row.get("available") == "True"]
    clock_text = f"max observed inter-host offset {max(clock_offsets):.6f}s; P95 {percentile(clock_offsets, .95):.6f}s." if clock_offsets else None
    tcp_text = f"max observed Send-Q {max(tcp_queues):.0f} bytes." if tcp_queues else None
    lidar_text = f"P95 header age {percentile(lidar_age, .95):.6f}s. Header age is not pure network latency." if lidar_age else None
    imu_text = f"max receive interval {max(imu_gaps):.6f}s." if imu_gaps else None
    odom_text = f"median interval {percentile(odom_gaps, .5):.6f}s, max {max(odom_gaps):.6f}s." if odom_gaps else None
    cpu_text = f"max CPU {max(cpu):.2f}%." if cpu else None
    report = ["# Go2 Drift Diagnostics Report", "", f"Experiment: `{experiment}`", f"Mode: `{metadata.get('test_mode', 'unknown')}`", "",
              "## Evidence-Based Findings", "",
              f"1. Time synchronization: {judgement(bool(clock_offsets), clock_text)} ",
              f"2. Wired CycloneDDS communication: {judgement(bool(dds), 'DDS/interface samples recorded; inspect dds.csv for ping, interface, remote-node evidence.')}",
              f"3. Wireless TCP Bridge backlog: {judgement(bool(tcp_queues), tcp_text)}",
              f"4. LiDAR header age trend: {judgement(bool(lidar_age), lidar_text)}",
              f"5. IMU interruption: {judgement(bool(imu_gaps), imu_text)}",
              f"6. FAST-LIO output frequency: {judgement(bool(odom_gaps), odom_text)}",
              f"7. FAST-LIO first anomaly: {judgement(any(row.get('module') == 'fastlio' for row in events), 'see event timeline below.')}",
              f"8. ICP global correction: {judgement(bool(available_icp), 'ICP TF samples recorded; transform jumps are marked in events.csv.')}",
              f"9. Global localization anomaly: {judgement(bool(available_global), 'global pose samples recorded; inspect events.csv chronology.')}",
              f"10. CPU/memory/disk bottleneck: {judgement(bool(cpu), cpu_text)}", "", "## Event Timeline", ""]
    if events:
        report.append("| elapsed s | module | severity | event | description |\n|---:|---|---|---|---|")
        report.extend(f"| {row.get('elapsed_time','')} | {row.get('module','')} | {row.get('severity','')} | {row.get('event_type','')} | {row.get('description','')} |" for row in events)
    else:
        report.append("Unable to determine: no event data was recorded.")
    (analysis / "report.md").write_text("\n".join(report) + "\n", encoding="utf-8")
    return analysis / "report.md"


def main(argv=None):
    parser = argparse.ArgumentParser(description="Analyze a go2_drift_diagnostics experiment")
    parser.add_argument("experiment")
    arguments = parser.parse_args(argv)
    print(analyze(arguments.experiment))


if __name__ == "__main__":
    main()
