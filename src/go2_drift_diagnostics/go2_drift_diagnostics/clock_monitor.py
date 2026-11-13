"""Clock observations. NTP reference health and inter-host offset stay separate."""

import re
import time

from .common import CsvWriter, command_output, iso_time, percentile, ssh_output, unix_time


TRACKING_KEYS = ("Reference ID", "Last offset", "RMS offset", "Root dispersion", "Leap status")


def parse_tracking(text):
    values = {"reference_id": "", "last_offset_s": None, "rms_offset_s": None,
              "root_dispersion_s": None, "leap_status": ""}
    mapping = {"Reference ID": "reference_id", "Last offset": "last_offset_s",
               "RMS offset": "rms_offset_s", "Root dispersion": "root_dispersion_s",
               "Leap status": "leap_status"}
    for line in text.splitlines():
        if ":" not in line:
            continue
        key, value = (part.strip() for part in line.split(":", 1))
        if key not in mapping:
            continue
        destination = mapping[key]
        if destination.endswith("_s"):
            match = re.search(r"[-+]?\d+(?:\.\d+)?", value)
            values[destination] = float(match.group()) if match else None
            # chronyc commonly prints milliseconds, microseconds, or nanoseconds.
            if match and "milliseconds" in value:
                values[destination] /= 1e3
            elif match and "microseconds" in value:
                values[destination] /= 1e6
            elif match and "nanoseconds" in value:
                values[destination] /= 1e9
        else:
            values[destination] = value
    return values


def collect_local_clock():
    now_before = unix_time()
    tracking = command_output(["chronyc", "tracking"], timeout=2.0)
    timedatectl = command_output(["timedatectl", "show", "--property=NTPSynchronized", "--property=NTPService"], timeout=2.0)
    return {"system_time": now_before, "tracking": parse_tracking(tracking["stdout"]),
            "chronyc_ok": tracking["returncode"] == 0, "timedatectl": timedatectl["stdout"].strip()}


def collect_remote_clock(user, host, timeout):
    # date emits epoch seconds only; it avoids locale/timezone parsing and never sets a clock.
    command = "date +%s.%N; chronyc tracking 2>/dev/null; timedatectl show --property=NTPSynchronized --property=NTPService 2>/dev/null"
    result = ssh_output(user, host, command, timeout)
    lines = result["stdout"].splitlines()
    remote_time = None
    if lines:
        try:
            remote_time = float(lines[0].strip())
        except ValueError:
            pass
    return {"remote_time": remote_time, "tracking": parse_tracking(result["stdout"]),
            "ok": result["returncode"] == 0 and remote_time is not None,
            "error": result["stderr"].strip()[:300]}


class ClockMonitor:
    def __init__(self, path, event_monitor, ssh_config, reliable_threshold_s):
        self.writer = CsvWriter(path, [
            "timestamp", "iso_time", "local_time", "remote_time", "interhost_offset_s", "offset_corrected_available",
            "local_chronyc_ok", "local_reference_id", "local_last_offset_s", "local_rms_offset_s", "local_root_dispersion_s", "local_leap_status",
            "remote_chronyc_ok", "remote_reference_id", "remote_last_offset_s", "remote_rms_offset_s", "remote_root_dispersion_s", "remote_leap_status",
            "ssh_failures", "ssh_error",
        ])
        self.events = event_monitor
        self.ssh = ssh_config
        self.reliable_threshold_s = reliable_threshold_s
        self.ssh_failures = 0
        self.offsets = []
        self.latest_offset_s = None
        self.offset_reliable = False

    def sample(self):
        local = collect_local_clock()
        remote = collect_remote_clock(self.ssh["user"], self.ssh["host"], self.ssh["timeout"])
        now = unix_time()
        offset = remote["remote_time"] - local["system_time"] if remote["remote_time"] is not None else None
        if remote["ok"]:
            self.latest_offset_s = offset
            self.offsets.append(abs(offset))
            self.offsets = self.offsets[-36000:]
            self.offset_reliable = abs(offset) <= self.reliable_threshold_s
        else:
            self.ssh_failures += 1
            self.events.emit("clock", "WARNING", "remote_clock_unavailable", remote["error"] or "password-free SSH clock query failed")
        row = {"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "local_time": local["system_time"],
               "remote_time": remote["remote_time"], "interhost_offset_s": offset,
               "offset_corrected_available": self.offset_reliable, "local_chronyc_ok": local["chronyc_ok"],
               "remote_chronyc_ok": remote["ok"], "ssh_failures": self.ssh_failures, "ssh_error": remote["error"]}
        for prefix, source in (("local", local["tracking"]), ("remote", remote["tracking"])):
            for key, value in source.items():
                row[prefix + "_" + key] = value
        self.writer.write(row)

    def summary(self):
        return {"max_abs_offset_s": max(self.offsets) if self.offsets else None,
                "mean_abs_offset_s": sum(self.offsets) / len(self.offsets) if self.offsets else None,
                "p95_abs_offset_s": percentile(self.offsets, .95), "p99_abs_offset_s": percentile(self.offsets, .99),
                "ssh_failures": self.ssh_failures}

    def close(self):
        self.writer.close()
