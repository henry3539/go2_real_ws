"""Portable Linux system and key process observations without psutil dependency."""

import os
import shutil
import time
from pathlib import Path

from .common import CsvWriter, iso_time, unix_time


def memory_info():
    fields = {}
    for line in Path("/proc/meminfo").read_text().splitlines():
        key, value = line.split(":", 1)
        fields[key] = int(value.split()[0]) * 1024
    return fields


def cpu_snapshot():
    fields = Path("/proc/stat").read_text().splitlines()[0].split()[1:]
    values = [int(value) for value in fields]
    return sum(values), values[3] + (values[4] if len(values) > 4 else 0)


class SystemMonitor:
    def __init__(self, path, event_monitor, output_directory):
        self.writer = CsvWriter(path, ["timestamp", "iso_time", "cpu_percent", "memory_percent", "available_memory_bytes", "disk_free_bytes",
                                       "disk_read_bytes_per_s", "disk_write_bytes_per_s", "fastlio_processes", "fastlio_cpu_percent",
                                       "icp_processes", "icp_cpu_percent", "nav2_processes", "nav2_cpu_percent", "self_rss_bytes",
                                       "diagnostic_cpu_percent", "diagnostic_writer_pending", "diagnostic_writer_dropped"])
        self.events, self.output_directory = event_monitor, output_directory
        self.last_cpu, self.last_disk, self.last_time = cpu_snapshot(), self._disk(), time.monotonic()
        self.last_process_ticks = {}
        self.last_self_ticks = None

    @staticmethod
    def _disk():
        values = {}
        for line in Path("/proc/diskstats").read_text().splitlines():
            parts = line.split()
            if len(parts) > 9:
                values[parts[2]] = (int(parts[5]) * 512, int(parts[9]) * 512)
        return sum(read for read, _ in values.values()), sum(write for _, write in values.values())

    @staticmethod
    def _processes():
        result = {"fastlio": {"count": 0, "ticks": 0}, "icp": {"count": 0, "ticks": 0}, "nav2": {"count": 0, "ticks": 0}}
        for pid in Path("/proc").glob("[0-9]*"):
            try:
                command = (pid / "cmdline").read_text(errors="ignore").lower()
            except OSError:
                continue
            for label, marker in (("fastlio", "fast_lio"), ("icp", "pcd_icp_localizer"), ("nav2", "nav2_")):
                if marker not in command:
                    continue
                try:
                    # utime/stime are fields 14/15, indexes 11/12 after the executable field.
                    stat = (pid / "stat").read_text(errors="ignore").split()
                    result[label]["ticks"] += int(stat[13]) + int(stat[14])
                    result[label]["count"] += 1
                except (OSError, IndexError, ValueError):
                    pass
        return result

    def sample(self):
        now, monotonic = unix_time(), time.monotonic()
        total, idle = cpu_snapshot()
        previous_total, previous_idle = self.last_cpu
        cpu = 100.0 * (1 - (idle - previous_idle) / max(1, total - previous_total))
        read, write = self._disk()
        elapsed = max(.001, monotonic - self.last_time)
        memory, processes = memory_info(), self._processes()
        free = shutil.disk_usage(self.output_directory).free
        rss = int(Path("/proc/self/statm").read_text().split()[1]) * os.sysconf("SC_PAGE_SIZE")
        self_stat = Path("/proc/self/stat").read_text().split()
        self_ticks = int(self_stat[13]) + int(self_stat[14])
        tick_rate = os.sysconf(os.sysconf_names["SC_CLK_TCK"])
        process_cpu = {label: 100.0 * (values["ticks"] - self.last_process_ticks.get(label, values["ticks"])) / tick_rate / elapsed
                       for label, values in processes.items()}
        self.last_process_ticks = {label: values["ticks"] for label, values in processes.items()}
        diagnostic_cpu = 0.0 if self.last_self_ticks is None else 100.0 * (self_ticks - self.last_self_ticks) / tick_rate / elapsed
        self.last_self_ticks = self_ticks
        writer_status = self.writer.status()
        self.writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "cpu_percent": cpu,
                           "memory_percent": 100 * (1 - memory["MemAvailable"] / memory["MemTotal"]), "available_memory_bytes": memory["MemAvailable"],
                           "disk_free_bytes": free, "disk_read_bytes_per_s": (read - self.last_disk[0]) / elapsed,
                           "disk_write_bytes_per_s": (write - self.last_disk[1]) / elapsed,
                           "fastlio_processes": processes["fastlio"]["count"], "fastlio_cpu_percent": process_cpu["fastlio"],
                           "icp_processes": processes["icp"]["count"], "icp_cpu_percent": process_cpu["icp"],
                           "nav2_processes": processes["nav2"]["count"], "nav2_cpu_percent": process_cpu["nav2"], "self_rss_bytes": rss,
                           "diagnostic_cpu_percent": diagnostic_cpu, "diagnostic_writer_pending": writer_status["pending"],
                           "diagnostic_writer_dropped": writer_status["dropped"]})
        self.last_cpu, self.last_disk, self.last_time = (total, idle), (read, write), monotonic

    def close(self):
        self.writer.close()
