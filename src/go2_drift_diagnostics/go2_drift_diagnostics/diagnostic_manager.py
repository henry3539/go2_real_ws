"""Single read-only ROS node coordinating bounded diagnostics sampling."""

import os
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from .bag_manager import BagManager
from .clock_monitor import ClockMonitor
from .common import BoundedWorker, CsvWriter, command_output, create_experiment_directory, iso_time, read_yaml, unix_time, write_metadata
from .dds_monitor import DdsMonitor
from .event_monitor import EventMonitor
from .localization_monitor import LocalizationMonitor
from .motion_monitor import MotionMonitor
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
        self.runtime_writer = CsvWriter(self.experiment / "system" / "diagnostic_runtime.csv", [
            "timestamp", "iso_time", "time_basis", "clock_pending", "clock_running", "clock_max_pending", "clock_dropped",
            "clock_last_duration_s", "communication_pending", "communication_running", "communication_max_pending",
            "communication_dropped", "communication_last_duration_s", "system_pending", "system_running", "system_max_pending",
            "system_dropped", "system_last_duration_s", "topic_received_messages", "topic_subscriptions", "motion_received_messages",
            "odom_messages", "icp_pose_messages", "csv_pending", "csv_max_pending", "csv_dropped",
        ])
        self.clock = ClockMonitor(self.experiment / "communication" / "clock.csv", self.events, self.ssh)
        self.topics = TopicDelayMonitor(self, self.experiment / "communication" / "topic_delay.csv", self.events,
                                        float(monitoring["topic_gap_warning_s"]), float(monitoring["header_age_warning_s"]),
                                        float(monitoring["event_rate_limit_s"]))
        self.motion = MotionMonitor(self, self.experiment / "localization", self.events)
        localization_parameters = {name: float(monitoring[name]) for name in (
            "odometry_jump_m", "odometry_jump_rad", "icp_jump_m", "icp_jump_rad", "tf_stale_s",
            "motion_speed_mismatch_mps", "motion_angular_mismatch_radps")}
        self.localization = LocalizationMonitor(self, self.experiment / "localization", self.events, localization_parameters, self.motion)
        self.system = SystemMonitor(self.experiment / "system" / "system.csv", self.events, self.experiment)
        self.communication = (DdsMonitor(self.experiment / "communication" / "dds.csv", self.events, self.network, self.ssh)
                              if self.mode == "wired" else
                              TcpBridgeMonitor(self.experiment / "communication" / "tcp_bridge.csv", self.events, self.network, self.ssh,
                                               self.config["tcp_bridge"]["ports"]))
        self.bag = BagManager(self.experiment / "rosbag", self.events, self.config["recording"])
        self.bag_started = False
        self._closing = False
        self._last_queue_event = {label: 0.0 for label in self.workers}
        self._next_task_time = {"clock": 0.0, "communication": 0.0, "system": 0.0}
        self._task_periods = {"clock": float(monitoring.get("clock_sample_period", monitoring["sample_period"])),
                              "communication": float(monitoring.get("communication_sample_period", monitoring["sample_period"])),
                              "system": float(monitoring.get("system_sample_period", monitoring["sample_period"]))}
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
        available = {name: values for name, values in self.get_topic_names_and_types()}
        self.motion.discover(available)
        self.localization.discover(available)
        if self.config["recording"]["bag_enabled"] and not self.bag_started:
            self.bag_started = self.bag.start(available)

    def _submit(self, label, method):
        if not self.workers[label].submit(method, lambda _, error: self._background_done(label, error)):
            now = unix_time()
            if now - self._last_queue_event[label] >= 10.0:
                self.events.emit("manager", "WARNING", "worker_sample_coalesced", f"Skipped {label} sample; prior bounded task is still pending or running")
                self._last_queue_event[label] = now

    def _background_done(self, label, error):
        if error and not self._closing:
            self.events.emit("manager", "WARNING", "sampling_failure", f"{label}: {error}")

    def _timer_tick(self):
        # All methods scheduled here use only local/remote read-only system interfaces.
        now = unix_time()
        for label, method in (("clock", self.clock.sample), ("communication", self.communication.sample), ("system", self.system.sample)):
            if now >= self._next_task_time[label]:
                self._submit(label, method)
                self._next_task_time[label] = now + self._task_periods[label]
        self.topics.sample()
        self.localization.sample_tf()
        self._record_runtime()
        if int(unix_time() - self.started_at) % 10 == 0:
            dropped = sum(worker.dropped for worker in self.workers.values())
            self.get_logger().info(f"mode={self.mode} topics={len(self.topics.subscriptions)} worker_dropped={dropped}")

    def _record_runtime(self):
        status = {name: worker.status() for name, worker in self.workers.items()}
        topic, motion, localization = self.topics.status(), self.motion.status(), self.localization.status()
        csv_statuses = [self.runtime_writer.status(), topic["writer"], motion["writer"], localization["odom_writer"]]
        now = unix_time()
        self.runtime_writer.write({
            "timestamp": f"{now:.6f}", "iso_time": iso_time(now), "time_basis": "laptop_unix_realtime",
            "topic_received_messages": topic["received_messages"], "topic_subscriptions": topic["subscriptions"],
            "motion_received_messages": motion["received_messages"], "odom_messages": localization["odom_messages"],
            "icp_pose_messages": localization["icp_pose_messages"], "csv_pending": sum(item["pending"] for item in csv_statuses),
            "csv_max_pending": max(item["max_pending"] for item in csv_statuses), "csv_dropped": sum(item["dropped"] for item in csv_statuses),
            **{f"{name}_{field}": value for name, values in status.items() for field, value in values.items()
               if field in ("pending", "running", "max_pending", "dropped", "last_duration_s")},
        })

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
        self.motion.close()
        self.runtime_writer.close()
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
    except RuntimeError:
        # Launch may invalidate the context while an incoming DDS sample is being converted during SIGINT.
        # Do not turn that shutdown race into a failed experiment; normal runtime conversion errors still propagate.
        if rclpy.ok():
            raise
    finally:
        if manager is not None:
            manager.close()
            manager.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
