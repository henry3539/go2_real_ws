"""Shared, dependency-light helpers for the diagnostics recorder."""

import csv
import json
import math
import os
import queue
import shutil
import subprocess
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

import yaml


def unix_time():
    return time.time()


def iso_time(timestamp=None):
    return datetime.fromtimestamp(timestamp or unix_time(), tz=timezone.utc).isoformat()


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    low, high = math.floor(index), math.ceil(index)
    if low == high:
        return ordered[low]
    return ordered[low] + (ordered[high] - ordered[low]) * (index - low)


def safe_float(value, default=None):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def read_yaml(path):
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


class CsvWriter:
    """Bounded asynchronous CSV writer suitable for ROS subscription callbacks."""

    def __init__(self, path, fieldnames, max_pending=4096, batch_size=128, flush_period_s=0.5):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._stream = self.path.open("w", newline="", encoding="utf-8", buffering=1024 * 1024)
        self._writer = csv.DictWriter(self._stream, fieldnames=fieldnames, extrasaction="ignore")
        self._writer.writeheader()
        self.fieldnames = fieldnames
        self._rows = queue.Queue(maxsize=max_pending)
        self._stop = threading.Event()
        self._batch_size = batch_size
        self._flush_period_s = flush_period_s
        self.accepted = 0
        self.written = 0
        self.dropped = 0
        self.max_pending = 0
        self._stats_lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, name=f"csv-{self.path.stem}", daemon=True)
        self._thread.start()

    def write(self, row):
        normalized = {name: row.get(name, "") for name in self.fieldnames}
        try:
            self._rows.put_nowait(normalized)
            with self._stats_lock:
                self.accepted += 1
                self.max_pending = max(self.max_pending, self._rows.qsize())
            return True
        except queue.Full:
            with self._stats_lock:
                self.dropped += 1
            return False

    def _run(self):
        while not self._stop.is_set() or not self._rows.empty():
            batch = []
            try:
                first = self._rows.get(timeout=self._flush_period_s)
            except queue.Empty:
                continue
            if first is None:
                self._rows.task_done()
                continue
            batch.append(first)
            while len(batch) < self._batch_size:
                try:
                    item = self._rows.get_nowait()
                    if item is None:
                        self._rows.task_done()
                        continue
                    batch.append(item)
                except queue.Empty:
                    break
            self._writer.writerows(batch)
            self._stream.flush()
            with self._stats_lock:
                self.written += len(batch)
            for _ in batch:
                self._rows.task_done()

    def status(self):
        with self._stats_lock:
            return {"pending": self._rows.qsize(), "max_pending": self.max_pending,
                    "accepted": self.accepted, "written": self.written, "dropped": self.dropped}

    def close(self):
        self._stop.set()
        try:
            self._rows.put_nowait(None)
        except queue.Full:
            pass
        self._thread.join(timeout=2.0)
        if not self._stream.closed:
            self._stream.flush()
            self._stream.close()


class BoundedWorker:
    """A bounded set of workers for slow read-only commands, never ROS callbacks."""

    def __init__(self, max_pending=2, workers=1):
        self._jobs = queue.Queue(maxsize=max_pending)
        self._stop = threading.Event()
        self.dropped = 0
        self.completed = 0
        self.failed = 0
        self.last_duration_s = None
        self.max_duration_s = 0.0
        self.max_pending = 0
        self._running = 0
        self._stats_lock = threading.Lock()
        self._threads = [threading.Thread(target=self._run, name=f"diagnostic-read-worker-{index}", daemon=True)
                         for index in range(workers)]
        for thread in self._threads:
            thread.start()

    def submit(self, function, callback, coalesce=True):
        with self._stats_lock:
            if coalesce and (self._running or not self._jobs.empty()):
                self.dropped += 1
                return False
        try:
            self._jobs.put_nowait((function, callback))
            with self._stats_lock:
                self.max_pending = max(self.max_pending, self._jobs.qsize())
            return True
        except queue.Full:
            with self._stats_lock:
                self.dropped += 1
            return False

    def _run(self):
        while not self._stop.is_set():
            try:
                function, callback = self._jobs.get(timeout=0.2)
            except queue.Empty:
                continue
            started = time.monotonic()
            with self._stats_lock:
                self._running += 1
            try:
                callback(function(), None)
            except Exception as error:  # A failed observation is recorded by the caller.
                with self._stats_lock:
                    self.failed += 1
                callback(None, error)
            finally:
                duration = time.monotonic() - started
                with self._stats_lock:
                    self._running -= 1
                    self.completed += 1
                    self.last_duration_s = duration
                    self.max_duration_s = max(self.max_duration_s, duration)
                self._jobs.task_done()

    def status(self):
        with self._stats_lock:
            return {"pending": self._jobs.qsize(), "running": self._running,
                    "max_pending": self.max_pending, "dropped": self.dropped,
                    "completed": self.completed, "failed": self.failed,
                    "last_duration_s": self.last_duration_s, "max_duration_s": self.max_duration_s}

    def close(self):
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=1.0)


def command_output(command, timeout=3.0):
    """Run a local read-only command with a hard timeout and captured output."""
    result = subprocess.run(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            timeout=timeout, check=False)
    return {"returncode": result.returncode, "stdout": result.stdout, "stderr": result.stderr}


def ssh_output(user, host, command, timeout=3.0):
    """Password-free SSH only. BatchMode prevents password prompts from blocking diagnostics."""
    return command_output([
        "ssh", "-o", "BatchMode=yes", "-o", f"ConnectTimeout={max(1, int(timeout))}",
        "-o", "StrictHostKeyChecking=accept-new", f"{user}@{host}", command,
    ], timeout=timeout + 1.0)


def interface_stats(interface):
    path = Path("/proc/net/dev")
    if not path.exists():
        return {"available": False}
    for line in path.read_text(encoding="utf-8").splitlines():
        if ":" not in line or line.split(":", 1)[0].strip() != interface:
            continue
        values = line.split(":", 1)[1].split()
        state_path = Path("/sys/class/net") / interface
        mtu_path = state_path / "mtu"
        return {
            "available": True, "rx_bytes": int(values[0]), "rx_packets": int(values[1]),
            "rx_errors": int(values[2]), "rx_dropped": int(values[3]),
            "tx_bytes": int(values[8]), "tx_packets": int(values[9]),
            "tx_errors": int(values[10]), "tx_dropped": int(values[11]),
            "operstate": (state_path / "operstate").read_text().strip() if state_path.exists() else "unknown",
            "mtu": int(mtu_path.read_text().strip()) if mtu_path.exists() else None,
        }
    return {"available": False}


def disk_free_gb(path):
    return shutil.disk_usage(path).free / (1024 ** 3)


def create_experiment_directory(output_dir, mode):
    root = Path(os.path.expanduser(output_dir))
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    experiment = root / f"{mode}_{stamp}"
    suffix = 1
    while experiment.exists():
        experiment = root / f"{mode}_{stamp}_{suffix:02d}"
        suffix += 1
    for relative in ("communication", "localization", "system", "rosbag", "analysis"):
        (experiment / relative).mkdir(parents=True, exist_ok=True)
    return experiment


def write_metadata(path, data):
    with Path(path).open("w", encoding="utf-8") as stream:
        yaml.safe_dump(data, stream, allow_unicode=True, sort_keys=False)


def append_json_line(path, payload):
    with Path(path).open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(payload, sort_keys=True) + "\n")
