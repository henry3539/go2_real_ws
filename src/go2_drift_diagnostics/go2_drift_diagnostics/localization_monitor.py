"""FAST-LIO odometry and read-only TF observations for ICP/global pose diagnostics."""

import math

from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformException, TransformListener

from .common import CsvWriter, iso_time, unix_time
from .topic_delay_monitor import stamp_to_seconds


def quaternion_angle(a, b):
    dot = abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3])
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def distance(a, b):
    return math.sqrt(sum((first - second) ** 2 for first, second in zip(a, b)))


class LocalizationMonitor:
    def __init__(self, node, directory, event_monitor, parameters):
        self.node, self.events, self.parameters = node, event_monitor, parameters
        self.odom_writer = CsvWriter(directory / "fastlio_odom.csv", ["timestamp", "iso_time", "header_stamp", "x", "y", "z", "qx", "qy", "qz", "qw",
                                                                         "linear_x", "linear_y", "linear_z", "angular_x", "angular_y", "angular_z", "interval_s", "position_delta_m", "rotation_delta_rad"])
        self.tf_writer = CsvWriter(directory / "icp_tf.csv", ["timestamp", "iso_time", "tf_stamp", "available", "x", "y", "z", "qx", "qy", "qz", "qw", "rotation_rad",
                                                                "interval_s", "translation_delta_m", "rotation_delta_rad", "query_failures", "error"])
        self.global_writer = CsvWriter(directory / "global_pose.csv", ["timestamp", "iso_time", "available", "x", "y", "z", "qx", "qy", "qz", "qw", "position_delta_m", "rotation_delta_rad", "error"])
        self.last_odom = self.last_tf = self.last_global = None
        self.tf_failures = 0
        self.latest_odom = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.subscription = node.create_subscription(Odometry, "/Odometry", self._on_odom, qos_profile_sensor_data)

    @staticmethod
    def _pose_values(pose):
        position, orientation = pose.position, pose.orientation
        return (position.x, position.y, position.z), (orientation.x, orientation.y, orientation.z, orientation.w)

    def _on_odom(self, message):
        now = unix_time()
        position, orientation = self._pose_values(message.pose.pose)
        linear, angular = message.twist.twist.linear, message.twist.twist.angular
        interval = now - self.last_odom[0] if self.last_odom else None
        position_delta = distance(position, self.last_odom[1]) if self.last_odom else None
        rotation_delta = quaternion_angle(orientation, self.last_odom[2]) if self.last_odom else None
        if position_delta is not None and position_delta > self.parameters["odometry_jump_m"]:
            self.events.emit("fastlio", "WARNING", "odometry_position_jump", f"/Odometry changed {position_delta:.3f}m")
        if rotation_delta is not None and rotation_delta > self.parameters["odometry_jump_rad"]:
            self.events.emit("fastlio", "WARNING", "odometry_rotation_jump", f"/Odometry rotated {rotation_delta:.3f}rad")
        self.last_odom, self.latest_odom = (now, position, orientation), (position, orientation)
        self.odom_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "header_stamp": stamp_to_seconds(message.header.stamp),
                                "x": position[0], "y": position[1], "z": position[2], "qx": orientation[0], "qy": orientation[1], "qz": orientation[2], "qw": orientation[3],
                                "linear_x": linear.x, "linear_y": linear.y, "linear_z": linear.z, "angular_x": angular.x, "angular_y": angular.y, "angular_z": angular.z,
                                "interval_s": interval, "position_delta_m": position_delta, "rotation_delta_rad": rotation_delta})

    def sample_tf(self):
        now = unix_time()
        try:
            transform = self.buffer.lookup_transform("map", "camera_init", self.node.get_clock().now(), timeout=Duration(seconds=0.05))
        except TransformException as error:
            self.tf_failures += 1
            self.tf_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "available": False, "query_failures": self.tf_failures, "error": str(error)[:300]})
            self.global_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "available": False, "error": "map->camera_init unavailable"})
            return
        translation, rotation = transform.transform.translation, transform.transform.rotation
        position, orientation = (translation.x, translation.y, translation.z), (rotation.x, rotation.y, rotation.z, rotation.w)
        interval = now - self.last_tf[0] if self.last_tf else None
        change = distance(position, self.last_tf[1]) if self.last_tf else None
        rotation_change = quaternion_angle(orientation, self.last_tf[2]) if self.last_tf else None
        if change is not None and change > self.parameters["icp_jump_m"]:
            self.events.emit("icp", "ERROR", "icp_transform_jump", f"map->camera_init changed {change:.3f}m")
        if rotation_change is not None and rotation_change > self.parameters["icp_jump_rad"]:
            self.events.emit("icp", "ERROR", "icp_rotation_jump", f"map->camera_init rotated {rotation_change:.3f}rad")
        self.last_tf = (now, position, orientation)
        self.tf_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "tf_stamp": stamp_to_seconds(transform.header.stamp), "available": True,
                              "x": position[0], "y": position[1], "z": position[2], "qx": orientation[0], "qy": orientation[1], "qz": orientation[2], "qw": orientation[3],
                              "rotation_rad": 2 * math.acos(min(1, abs(orientation[3]))), "interval_s": interval, "translation_delta_m": change,
                              "rotation_delta_rad": rotation_change, "query_failures": self.tf_failures, "error": ""})
        # Compose map->camera_init and camera_init->body using the current FAST-LIO odometry.
        if self.latest_odom is None:
            self.global_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "available": False, "error": "camera_init->body odometry unavailable"})
            return
        local_position, local_orientation = self.latest_odom
        # Full quaternion composition is intentionally delegated to TF below: this lookup uses both published raw transforms.
        try:
            global_transform = self.buffer.lookup_transform("map", "body", self.node.get_clock().now(), timeout=Duration(seconds=0.05))
            translation, rotation = global_transform.transform.translation, global_transform.transform.rotation
            gposition, gorientation = (translation.x, translation.y, translation.z), (rotation.x, rotation.y, rotation.z, rotation.w)
            delta = distance(gposition, self.last_global[0]) if self.last_global else None
            angle = quaternion_angle(gorientation, self.last_global[1]) if self.last_global else None
            self.last_global = (gposition, gorientation)
            self.global_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "available": True, "x": gposition[0], "y": gposition[1], "z": gposition[2],
                                      "qx": gorientation[0], "qy": gorientation[1], "qz": gorientation[2], "qw": gorientation[3], "position_delta_m": delta,
                                      "rotation_delta_rad": angle, "error": ""})
        except TransformException as error:
            self.global_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "available": False, "error": str(error)[:300]})

    def close(self):
        self.odom_writer.close()
        self.tf_writer.close()
        self.global_writer.close()
