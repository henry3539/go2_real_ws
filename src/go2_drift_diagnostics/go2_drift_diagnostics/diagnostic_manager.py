"""Single read-only ROS node coordinating bounded diagnostics sampling."""

import os
import signal
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from .bag_manager import BagManager
from .clock_monitor import ClockMonitor
from .common import BoundedWorker, command_output, create_experiment_directory, iso_time, read_yaml, unix_time, write_metadata
from .dds_monitor import DdsMonitor
from .event_monitor import EventMonitor
from .localization_monitor import LocalizationMonitor
from .system_monitor import SystemMonitor
from .tcp_bridge_monitor import TcpBridgeMonitor
from .topic_delay_monitor import TopicDelayMonitor


def default_config_path():
    return os.path.join(get_package_share_directory("go2_drift_diagnostics"), "config", "diagnostics.yaml")


class DiagnosticManager(Node):
    def __init__(self):
        super().__init__("go2_drift_diagnostics")
        self.declare_parameter("config_file", default_config_path())
        self.declare_parameter("test_mode", "")
        config_path = self.get_parameter("config_file").value
        self.config = read_yaml(config_path)
        requested_mode = self.get_parameter("test_mode").value or self.config.get("test_mode", "wireless")
        if requested_mode not in ("wired", "wireless"):
            raise ValueError("test_mode must be wired or wireless")
        self.mode = requested_mode
        self.started_at = unix_time()
        self.network = self.config["network"][self.mode]
        ssh_base = self.config["ssh"]
        self.ssh = {"user": ssh_base["user"], "host": ssh_base[f"{self.mode}_host"], "timeout": float(ssh_base["connect_timeout"])}
        monitoring = self.config["monitoring"]
        self.experiment = create_experiment_directory(self.config["recording"]["output_dir"], self.mode)
        self.events = EventMonitor(self.experiment / "localization" / "events.csv", self.started_at)
        self.events.emit("manager", "INFO", "experiment_started", f"{self.mode} diagnostics at {self.experiment}")
        self._write_snapshot(config_path)
        # Slow remote/DDS observations cannot delay system samples or each other.
        self.workers = {label: BoundedWorker(int(monitoring["worker_queue_size"]), workers=1)
                        for label in ("clock", "communication", "system")}
        self.clock = ClockMonitor(self.experiment / "communication" / "clock.csv", self.events, self.ssh,
                                  float(monitoring["clock_offset_reliable_s"]))
        self.topics = TopicDelayMonitor(self, self.experiment / "communication" / "topic_delay.csv", self.events, self.clock,
                                        float(monitoring["topic_gap_warning_s"]), float(monitoring["header_age_warning_s"]))
        localization_parameters = {name: float(monitoring[name]) for name in ("odometry_jump_m", "odometry_jump_rad", "icp_jump_m", "icp_jump_rad", "tf_stale_s")}
        self.localization = LocalizationMonitor(self, self.experiment / "localization", self.events, localization_parameters)
        self.system = SystemMonitor(self.experiment / "system" / "system.csv", self.events, self.experiment)
        self.communication = (DdsMonitor(self.experiment / "communication" / "dds.csv", self.events, self.network, self.ssh)
                              if self.mode == "wired" else
                              TcpBridgeMonitor(self.experiment / "communication" / "tcp_bridge.csv", self.events, self.network, self.ssh,
                                               self.config["tcp_bridge"]["ports"]))
        self.bag = BagManager(self.experiment / "rosbag", self.events, self.config["recording"])
        self.bag_started = False
        self._closing = False
        self.sample_period = float(monitoring["sample_period"])
        self.create_timer(self.sample_period, self._timer_tick)
        self.create_timer(float(monitoring["topic_discovery_period"]), self._discover_topics)
        self._discover_topics()
        self.get_logger().info(f"Read-only {self.mode} diagnostics recording to {self.experiment}")

    def _write_snapshot(self, config_path):
        environment = {key: os.environ.get(key, "") for key in ("RMW_IMPLEMENTATION", "ROS_DOMAIN_ID", "CYCLONEDDS_URI", "ROS_LOCALHOST_ONLY", "ROS_DISTRO")}
        metadata = {"started_at": iso_time(self.started_at), "started_at_unix": self.started_at, "test_mode": self.mode,
                    "config_file": config_path, "network": self.network, "ssh_host": self.ssh["host"], "ssh_user": self.ssh["user"],
                    "environment": environment, "safety": self.config["safety"],
                    "disabled_modules": ["tcp_bridge" if self.mode == "wired" else "cyclonedds"],
                    "notes": ["No motion commands are published.", "Header age is not a pure network latency measurement.",
                              "Remote observations require preconfigured public-key SSH; no passwords are stored or prompted for."]}
        write_metadata(self.experiment / "metadata.yaml", metadata)
        snapshot = command_output(["ip", "-brief", "address"], timeout=2.0)
        (self.experiment / "environment_snapshot.txt").write_text(snapshot["stdout"], encoding="utf-8")

    def _discover_topics(self):
        self.topics.discover()
        if self.config["recording"]["bag_enabled"] and not self.bag_started:
            types = {name: values for name, values in self.get_topic_names_and_types()}
            self.bag_started = self.bag.start(types)

    def _submit(self, label, method):
        if not self.workers[label].submit(method, lambda _, error: self._background_done(label, error)):
            self.events.emit("manager", "WARNING", "worker_queue_full", f"Skipped {label} sample; bounded worker is busy")

    def _background_done(self, label, error):
        if error and not self._closing:
            self.events.emit("manager", "WARNING", "sampling_failure", f"{label}: {error}")

    def _timer_tick(self):
        # All methods scheduled here use only local/remote read-only system interfaces.
        self._submit("clock", self.clock.sample)
        self._submit("communication", self.communication.sample)
        self._submit("system", self.system.sample)
        self.topics.sample()
        self.localization.sample_tf()
        if int(unix_time() - self.started_at) % 10 == 0:
            offset = self.clock.latest_offset_s
            dropped = sum(worker.dropped for worker in self.workers.values())
            self.get_logger().info(f"mode={self.mode} topics={len(self.topics.subscriptions)} clock_offset={offset if offset is not None else 'unavailable'} worker_dropped={dropped}")

    def close(self):
        if self._closing:
            return
        self._closing = True
        try:
            self.get_logger().info("Stopping bag recorder before closing diagnostic files")
        except Exception:
            pass
        try:
            self.bag.stop()
            for worker in self.workers.values():
                worker.close()
        except KeyboardInterrupt:
            # A launch supervisor can forward a second SIGINT while a timed SSH command unwinds.
            pass
        self.clock.close()
        self.topics.close()
        self.localization.close()
        self.system.close()
        self.communication.close()
        self.events.emit("manager", "INFO", "experiment_stopped", "diagnostics stopped cleanly")
        self.events.close()


def main(args=None):
    rclpy.init(args=args)
    manager = None
    try:
        manager = DiagnosticManager()
        rclpy.spin(manager)
    except KeyboardInterrupt:
        pass
    finally:
        if manager is not None:
            manager.close()
            manager.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
