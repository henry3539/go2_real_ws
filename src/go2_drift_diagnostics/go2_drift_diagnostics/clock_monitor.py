"""Clock reference observations; SSH transport is never used as a clock offset."""

import re
from .common import CsvWriter, command_output, iso_time, ssh_output, unix_time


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
    tracking = command_output(["chronyc", "tracking"], timeout=2.0)
    timedatectl = command_output(["timedatectl", "show", "--property=NTPSynchronized", "--property=NTPService"], timeout=2.0)
    parsed = parse_tracking(tracking["stdout"])
    return {"tracking": parsed, "chronyc_available": tracking["returncode"] == 0 and bool(parsed["reference_id"]),
            "timedatectl": timedatectl["stdout"].strip(), "error": tracking["stderr"].strip()[:300]}


def collect_remote_clock(user, host, timeout):
    command = "chronyc tracking 2>&1; printf '\\n__DIAGNOSTICS_TIMEDATECTL__\\n'; timedatectl show --property=NTPSynchronized --property=NTPService 2>&1"
    result = ssh_output(user, host, command, timeout)
    tracking_text, _, timedatectl = result["stdout"].partition("__DIAGNOSTICS_TIMEDATECTL__")
    parsed = parse_tracking(tracking_text)
    available = result["returncode"] == 0 and bool(parsed["reference_id"])
    return {"tracking": parsed, "chronyc_available": available, "timedatectl": timedatectl.strip(),
            "ssh_available": result["returncode"] == 0, "error": result["stderr"].strip()[:300]}


class ClockMonitor:
    def __init__(self, path, event_monitor, ssh_config):
        self.writer = CsvWriter(path, [
            "timestamp", "iso_time", "time_basis", "local_chronyc_available", "local_reference_id", "local_last_offset_s",
            "local_rms_offset_s", "local_root_dispersion_s", "local_leap_status", "local_timedatectl",
            "remote_ssh_available", "remote_chronyc_available", "remote_reference_id", "remote_last_offset_s",
            "remote_rms_offset_s", "remote_root_dispersion_s", "remote_leap_status", "remote_timedatectl",
            "ssh_failures", "remote_clock_status", "ssh_error",
        ])
        self.events = event_monitor
        self.ssh = ssh_config
        self.ssh_failures = 0

    def sample(self):
        local = collect_local_clock()
        remote = collect_remote_clock(self.ssh["user"], self.ssh["host"], self.ssh["timeout"])
        now = unix_time()
        if not remote["ssh_available"]:
            self.ssh_failures += 1
            self.events.emit("clock", "WARNING", "remote_clock_unavailable", remote["error"] or "password-free SSH clock query failed")
        elif not remote["chronyc_available"]:
            self.events.emit("clock", "WARNING", "remote_chrony_unavailable", "Remote SSH works but chrony tracking is unavailable")
        row = {"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "time_basis": "laptop_unix_realtime",
               "local_chronyc_available": local["chronyc_available"], "local_timedatectl": local["timedatectl"],
               "remote_ssh_available": remote["ssh_available"], "remote_chronyc_available": remote["chronyc_available"],
               "remote_timedatectl": remote["timedatectl"], "ssh_failures": self.ssh_failures,
               "remote_clock_status": "available" if remote["chronyc_available"] else "unavailable", "ssh_error": remote["error"]}
        for prefix, source in (("local", local["tracking"]), ("remote", remote["tracking"])):
            for key, value in source.items():
                row[prefix + "_" + key] = value
        self.writer.write(row)

    def close(self):
        self.writer.close()
