"""Read-only FAST-LIO, ICP pose, and latest-available TF diagnostics."""

import math
from collections import deque

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .common import CsvWriter, iso_time, percentile, unix_time
from .topic_delay_monitor import stamp_to_seconds


def quaternion_angle(first, second):
    dot = abs(sum(a * b for a, b in zip(first, second)))
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def distance(first, second):
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(first, second)))


class TfStatistics:
    """Small, testable statistics accumulator for one TF edge."""

    def __init__(self, name):
        self.name = name
        self.successes = self.failures = self.updates = 0
        self.ages = deque(maxlen=36000)
        self.first_sample = self.last_sample = self.last_tf_stamp = None

    def record(self, sample_time, tf_stamp=None, data_age_s=None, success=False):
        self.first_sample = self.first_sample if self.first_sample is not None else sample_time
        self.last_sample = sample_time
        if not success:
            self.failures += 1
            return
        self.successes += 1
        if data_age_s is not None:
            self.ages.append(data_age_s)
        if tf_stamp is not None and tf_stamp > 0 and tf_stamp != self.last_tf_stamp:
            self.updates += 1
            self.last_tf_stamp = tf_stamp

    def summary(self):
        total = self.successes + self.failures
        elapsed = max(0.0, (self.last_sample or 0.0) - (self.first_sample or 0.0))
        return {"success_count": self.successes, "failure_count": self.failures,
                "success_rate": self.successes / total if total else None,
                "update_count": self.updates, "update_rate_hz": self.updates / elapsed if elapsed else None,
                "max_data_age_s": max(self.ages) if self.ages else None,
                "p50_data_age_s": percentile(list(self.ages), .5), "p95_data_age_s": percentile(list(self.ages), .95)}


class LocalizationMonitor:
    TF_EDGES = (("map_to_camera_init", "map", "camera_init"), ("camera_init_to_body", "camera_init", "body"))

    def __init__(self, node, directory, event_monitor, parameters, motion_monitor):
        self.node, self.events, self.parameters, self.motion = node, event_monitor, parameters, motion_monitor
        self.odom_writer = CsvWriter(directory / "fastlio_odom.csv", [
            "timestamp", "iso_time", "time_basis", "header_stamp", "receive_time", "x", "y", "z", "qx", "qy", "qz", "qw",
            "linear_x", "linear_y", "linear_z", "angular_x", "angular_y", "angular_z", "interval_s", "header_interval_s",
            "position_delta_m", "rotation_delta_rad", "computed_linear_speed_mps", "computed_angular_speed_radps",
            "cmd_vel_linear_speed_mps", "limited_cmd_vel_linear_speed_mps", "cmd_vel_angular_speed_radps", "limited_cmd_vel_angular_speed_radps",
            "motion_speed_mismatch", "motion_angular_mismatch", "message_count",
        ])
        tf_fields = [
            "timestamp", "iso_time", "time_basis", "transform", "target_frame", "source_frame", "sample_ros_time", "tf_stamp",
            "tf_stamp_zero", "tf_data_age_s", "tf_data_age_basis", "available", "x", "y", "z", "qx", "qy", "qz", "qw",
            "sample_interval_s", "translation_delta_m", "rotation_delta_rad", "query_failures", "error",
        ]
        self.tf_writer = CsvWriter(directory / "icp_tf.csv", tf_fields)
        self.fastlio_tf_writer = CsvWriter(directory / "fastlio_tf.csv", tf_fields)
        self.tf_summary_writer = CsvWriter(directory / "tf_summary.csv", [
            "timestamp", "transform", "success_count", "failure_count", "success_rate", "update_count", "update_rate_hz",
            "max_data_age_s", "p50_data_age_s", "p95_data_age_s",
        ])
        self.global_writer = CsvWriter(directory / "global_pose.csv", [
            "timestamp", "iso_time", "time_basis", "available", "x", "y", "z", "qx", "qy", "qz", "qw",
            "position_delta_m", "rotation_delta_rad", "error",
        ])
        self.icp_pose_writer = CsvWriter(directory / "icp_pose.csv", [
            "timestamp", "iso_time", "time_basis", "header_stamp", "receive_time", "header_age_s", "x", "y", "z", "qx", "qy", "qz", "qw",
            "position_delta_m", "rotation_delta_rad", "message_count",
        ])
        self.icp_quality_writer = CsvWriter(directory / "icp_quality_interface.csv", [
            "timestamp", "iso_time", "available", "candidate_topics", "note",
        ])
        self.last_odom = self.last_global = self.last_icp_pose = None
        self.last_tf = {name: None for name, _, _ in self.TF_EDGES}
        self.tf_failures = {name: 0 for name, _, _ in self.TF_EDGES}
        self.tf_stats = {name: TfStatistics(name) for name, _, _ in self.TF_EDGES}
        self.odom_count = self.icp_pose_count = 0
        self._quality_reported = False
        self._last_event = {}
        self.subscriptions = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.subscriptions["/Odometry"] = node.create_subscription(Odometry, "/Odometry", self._on_odom, qos_profile_sensor_data)

    def discover(self, available):
        topic = "/localization/pose"
        if topic in available and topic not in self.subscriptions:
            if "geometry_msgs/msg/PoseWithCovarianceStamped" in available[topic]:
                self.subscriptions[topic] = self.node.create_subscription(
                    PoseWithCovarianceStamped, topic, self._on_icp_pose, qos_profile_sensor_data)
                self.events.emit("icp", "INFO", "icp_pose_subscribed", topic)
            else:
                self.events.emit("icp", "WARNING", "icp_pose_type_unsupported", str(available[topic]))
        if not self._quality_reported:
            candidates = sorted(name for name in available if any(token in name.lower() for token in ("rmse", "fitness", "match_quality", "inlier")))
            self.icp_quality_writer.write({"timestamp": f"{unix_time():.6f}", "iso_time": iso_time(), "available": bool(candidates),
                                           "candidate_topics": "|".join(candidates),
                                           "note": "Only existing published quality interfaces may be subscribed; no ICP metric is inferred from TF."})
            if not candidates:
                self.events.emit("icp", "INFO", "icp_quality_interface_unavailable", "No published RMSE, fitness, or inlier topic found")
            self._quality_reported = True

    @staticmethod
    def _pose_values(pose):
        return ((pose.position.x, pose.position.y, pose.position.z),
                (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w))

    def _motion_values(self):
        values = self.motion.latest_motion()
        command = values.get("/cmd_vel") or {}
        limited = values.get("/go2/motion_bridge/limited_cmd_vel") or {}
        return (command.get("linear_speed_mps"), limited.get("linear_speed_mps"),
                command.get("angular_speed_radps"), limited.get("angular_speed_radps"))

    def _emit_rate_limited(self, module, event_type, description, period_s=2.0):
        now = unix_time()
        key = (module, event_type)
        if now - self._last_event.get(key, float("-inf")) >= period_s:
            self.events.emit(module, "WARNING", event_type, description)
            self._last_event[key] = now

    def _on_odom(self, message):
        now = unix_time()
        position, orientation = self._pose_values(message.pose.pose)
        linear, angular = message.twist.twist.linear, message.twist.twist.angular
        stamp = stamp_to_seconds(message.header.stamp)
        interval = now - self.last_odom[0] if self.last_odom else None
        header_interval = stamp - self.last_odom[3] if self.last_odom and stamp and self.last_odom[3] else None
        elapsed = header_interval if header_interval and header_interval > 0 else interval
        position_delta = distance(position, self.last_odom[1]) if self.last_odom else None
        rotation_delta = quaternion_angle(orientation, self.last_odom[2]) if self.last_odom else None
        computed_linear = position_delta / elapsed if position_delta is not None and elapsed and elapsed > 0 else None
        computed_angular = rotation_delta / elapsed if rotation_delta is not None and elapsed and elapsed > 0 else None
        cmd_linear, limited_linear, cmd_angular, limited_angular = self._motion_values()
        expected_linear = limited_linear if limited_linear is not None else cmd_linear
        expected_angular = limited_angular if limited_angular is not None else cmd_angular
        mismatch = bool(computed_linear is not None and expected_linear is not None and
                        computed_linear > expected_linear + self.parameters["motion_speed_mismatch_mps"])
        angular_mismatch = bool(computed_angular is not None and expected_angular is not None and
                                computed_angular > expected_angular + self.parameters["motion_angular_mismatch_radps"])
        if position_delta is not None and position_delta > self.parameters["odometry_jump_m"]:
            self._emit_rate_limited("fastlio", "odometry_position_jump", f"/Odometry changed {position_delta:.3f}m")
        if rotation_delta is not None and rotation_delta > self.parameters["odometry_jump_rad"]:
            self._emit_rate_limited("fastlio", "odometry_rotation_jump", f"/Odometry rotated {rotation_delta:.3f}rad")
        if mismatch or angular_mismatch:
            self._emit_rate_limited("fastlio", "odometry_motion_mismatch", "FAST-LIO computed motion exceeds last observed command; inspect timing and measurement context")
        self.odom_count += 1
        self.last_odom = (now, position, orientation, stamp)
        self.odom_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "time_basis": "laptop_unix_realtime",
                                "header_stamp": stamp, "receive_time": now, "x": position[0], "y": position[1], "z": position[2],
                                "qx": orientation[0], "qy": orientation[1], "qz": orientation[2], "qw": orientation[3],
                                "linear_x": linear.x, "linear_y": linear.y, "linear_z": linear.z, "angular_x": angular.x, "angular_y": angular.y,
                                "angular_z": angular.z, "interval_s": interval, "header_interval_s": header_interval,
                                "position_delta_m": position_delta, "rotation_delta_rad": rotation_delta,
                                "computed_linear_speed_mps": computed_linear, "computed_angular_speed_radps": computed_angular,
                                "cmd_vel_linear_speed_mps": cmd_linear, "limited_cmd_vel_linear_speed_mps": limited_linear,
                                "cmd_vel_angular_speed_radps": cmd_angular, "limited_cmd_vel_angular_speed_radps": limited_angular,
                                "motion_speed_mismatch": mismatch, "motion_angular_mismatch": angular_mismatch, "message_count": self.odom_count})

    def _on_icp_pose(self, message):
        now = unix_time()
        position, orientation = self._pose_values(message.pose.pose)
        delta = distance(position, self.last_icp_pose[0]) if self.last_icp_pose else None
        angle = quaternion_angle(orientation, self.last_icp_pose[1]) if self.last_icp_pose else None
        self.last_icp_pose = (position, orientation)
        self.icp_pose_count += 1
        stamp = stamp_to_seconds(message.header.stamp)
        self.icp_pose_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "time_basis": "laptop_unix_realtime",
                                    "header_stamp": stamp, "receive_time": now, "header_age_s": now - stamp if stamp and stamp > 0 else None,
                                    "x": position[0], "y": position[1], "z": position[2], "qx": orientation[0], "qy": orientation[1],
                                    "qz": orientation[2], "qw": orientation[3], "position_delta_m": delta, "rotation_delta_rad": angle,
                                    "message_count": self.icp_pose_count})

    def _record_tf(self, name, target, source, sample_unix, sample_ros):
        writer = self.tf_writer if name == "map_to_camera_init" else self.fastlio_tf_writer
        try:
            transform = self.buffer.lookup_transform(target, source, Time(), timeout=Duration(seconds=0.05))
        except TransformException as error:
            self.tf_failures[name] += 1
            self.tf_stats[name].record(sample_unix, success=False)
            writer.write({"timestamp": f"{sample_unix:.6f}", "iso_time": iso_time(sample_unix), "time_basis": "laptop_unix_realtime",
                          "transform": name, "target_frame": target, "source_frame": source, "sample_ros_time": sample_ros,
                          "available": False, "query_failures": self.tf_failures[name], "error": str(error)[:300]})
            return None
        translation, rotation = transform.transform.translation, transform.transform.rotation
        position, orientation = (translation.x, translation.y, translation.z), (rotation.x, rotation.y, rotation.z, rotation.w)
        tf_stamp = stamp_to_seconds(transform.header.stamp)
        zero_stamp = tf_stamp is None or tf_stamp == 0.0
        data_age = sample_ros - tf_stamp if not zero_stamp else None
        previous = self.last_tf[name]
        interval = sample_unix - previous[0] if previous else None
        movement = distance(position, previous[1]) if previous else None
        angle = quaternion_angle(orientation, previous[2]) if previous else None
        self.last_tf[name] = (sample_unix, position, orientation, tf_stamp)
        self.tf_stats[name].record(sample_unix, tf_stamp, data_age, success=True)
        if data_age is not None and data_age > self.parameters["tf_stale_s"]:
            self._emit_rate_limited("tf", "tf_data_stale", f"{name}: latest TF data age {data_age:.3f}s")
        writer.write({"timestamp": f"{sample_unix:.6f}", "iso_time": iso_time(sample_unix), "time_basis": "laptop_unix_realtime",
                      "transform": name, "target_frame": target, "source_frame": source, "sample_ros_time": sample_ros, "tf_stamp": tf_stamp,
                      "tf_stamp_zero": zero_stamp, "tf_data_age_s": data_age,
                      "tf_data_age_basis": "ros_clock_now_minus_tf_header_stamp" if not zero_stamp else "unavailable_zero_tf_stamp",
                      "available": True, "x": position[0], "y": position[1], "z": position[2], "qx": orientation[0], "qy": orientation[1],
                      "qz": orientation[2], "qw": orientation[3], "sample_interval_s": interval, "translation_delta_m": movement,
                      "rotation_delta_rad": angle, "query_failures": self.tf_failures[name], "error": ""})
        return position, orientation

    def sample_tf(self):
        sample_unix = unix_time()
        sample_ros = self.node.get_clock().now().nanoseconds * 1e-9
        for name, target, source in self.TF_EDGES:
            self._record_tf(name, target, source, sample_unix, sample_ros)
        for name, stats in self.tf_stats.items():
            self.tf_summary_writer.write({"timestamp": f"{sample_unix:.6f}", "transform": name, **stats.summary()})
        try:
            global_transform = self.buffer.lookup_transform("map", "body", Time(), timeout=Duration(seconds=0.05))
            translation, rotation = global_transform.transform.translation, global_transform.transform.rotation
            position, orientation = (translation.x, translation.y, translation.z), (rotation.x, rotation.y, rotation.z, rotation.w)
            delta = distance(position, self.last_global[0]) if self.last_global else None
            angle = quaternion_angle(orientation, self.last_global[1]) if self.last_global else None
            self.last_global = (position, orientation)
            self.global_writer.write({"timestamp": f"{sample_unix:.6f}", "iso_time": iso_time(sample_unix), "time_basis": "laptop_unix_realtime",
                                      "available": True, "x": position[0], "y": position[1], "z": position[2], "qx": orientation[0], "qy": orientation[1],
                                      "qz": orientation[2], "qw": orientation[3], "position_delta_m": delta, "rotation_delta_rad": angle, "error": ""})
        except TransformException as error:
            self.global_writer.write({"timestamp": f"{sample_unix:.6f}", "iso_time": iso_time(sample_unix), "time_basis": "laptop_unix_realtime",
                                      "available": False, "error": str(error)[:300]})

    def status(self):
        return {"odom_messages": self.odom_count, "icp_pose_messages": self.icp_pose_count,
                "tf": {name: stats.summary() for name, stats in self.tf_stats.items()}, "odom_writer": self.odom_writer.status()}

    def close(self):
        for writer in (self.odom_writer, self.tf_writer, self.fastlio_tf_writer, self.tf_summary_writer,
                       self.global_writer, self.icp_pose_writer, self.icp_quality_writer):
            writer.close()
