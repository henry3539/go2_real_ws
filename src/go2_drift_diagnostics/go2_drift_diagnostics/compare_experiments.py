"""Small comparison utility for repeated wired/wireless experiments."""

import argparse
import csv
from pathlib import Path

from .common import percentile, safe_float


def metric(path, column):
    try:
        with open(path, newline="", encoding="utf-8") as stream:
            values = [safe_float(row.get(column)) for row in csv.DictReader(stream)]
    except FileNotFoundError:
        return None
    values = [value for value in values if value is not None]
    return percentile(values, .95) if values else None


def main(argv=None):
    parser = argparse.ArgumentParser(description="Compare diagnostics experiment P95 metrics")
    parser.add_argument("experiments", nargs="+")
    arguments = parser.parse_args(argv)
    print("experiment,p95_lidar_header_age_s,p95_imu_interval_s,p95_local_chrony_last_offset_s")
    for value in arguments.experiments:
        root = Path(value).expanduser()
        communication = root / "communication"
        print(",".join([str(root), str(metric(communication / "topic_delay.csv", "header_age_s") or ""),
                  str(metric(communication / "topic_delay.csv", "interval_s") or ""), str(metric(communication / "clock.csv", "local_last_offset_s") or "")]))


if __name__ == "__main__":
    main()
