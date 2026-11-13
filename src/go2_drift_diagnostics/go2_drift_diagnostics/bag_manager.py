"""Lifecycle wrapper around ros2 bag record. It never publishes data or controls nodes."""

import signal
import subprocess
from pathlib import Path

from .common import disk_free_gb, unix_time


class BagManager:
    CANDIDATES = ("/livox/lidar", "/livox/imu", "/Odometry", "/cloud_registered", "/cloud_registered_body", "/tf", "/tf_static", "/initialpose", "/cmd_vel", "/go2/motion_bridge/limited_cmd_vel", "/localization/pose", "/localization/aligned_cloud", "/localization/map_cloud")

    def __init__(self, directory, event_monitor, recording):
        self.directory, self.events, self.recording = Path(directory), event_monitor, recording
        self.process, self.started_at, self.topics = None, None, []

    def start(self, topic_types):
        self.topics = [topic for topic in self.CANDIDATES if topic in topic_types]
        required = float(self.recording["minimum_free_gb"])
        if disk_free_gb(self.directory) < required:
            self.events.emit("bag", "ERROR", "insufficient_disk_space", f"Bag disabled: less than {required:.1f} GiB free")
            return False
        if not self.topics:
            self.events.emit("bag", "WARNING", "no_topics_for_bag", "No requested ROS topics currently exist")
            return False
        command = ["ros2", "bag", "record", "-o", str(self.directory / "experiment")]
        if self.recording["split_enabled"]:
            command += ["--max-bag-size", str(int(self.recording["max_bag_size_bytes"]))]
        command += self.topics
        try:
            self.process = subprocess.Popen(command, start_new_session=True)
            self.started_at = unix_time()
            self.events.emit("bag", "INFO", "bag_started", f"Recording {len(self.topics)} topics to {self.directory}")
            return True
        except OSError as error:
            self.events.emit("bag", "ERROR", "bag_start_failed", str(error))
            return False

    def stop(self):
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                self.process.wait(timeout=5.0)
        self.events.emit("bag", "INFO", "bag_stopped", f"Bag recorder exit code {self.process.returncode}")
