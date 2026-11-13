#!/usr/bin/env python3
"""Relocalize real FAST-LIO registered clouds in a fixed PCD map.

The PCD parsing, downsampling, rigid transform estimation, and point-to-point
ICP implementation are migrated from go2_fastlio_localization.  The original
simulation/Nav2 odom bridge is intentionally not used: real FAST-LIO already
publishes camera_init -> body, while this node publishes only map ->
camera_init after initialization.
"""

import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster


def load_binary_pcd(path):
    """Load finite XYZ points from the binary PCD format used by FAST-LIO."""
    header = {}
    with open(path, "rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError("PCD header is incomplete")
            text = line.decode("ascii").strip()
            if not text or text.startswith("#"):
                continue
            parts = text.split()
            header[parts[0].upper()] = parts[1:]
            if parts[0].upper() == "DATA":
                break

        if header["DATA"][0].lower() != "binary":
            raise RuntimeError("Only binary PCD files are supported")

        fields = header["FIELDS"]
        sizes = [int(value) for value in header["SIZE"]]
        types = header["TYPE"]
        counts = [int(value) for value in header.get("COUNT", ["1"] * len(fields))]
        point_count = int(header["POINTS"][0])
        format_map = {
            ("F", 4): "<f4", ("F", 8): "<f8",
            ("I", 1): "<i1", ("I", 2): "<i2", ("I", 4): "<i4",
            ("U", 1): "<u1", ("U", 2): "<u2", ("U", 4): "<u4",
        }
        offsets, formats, offset = [], [], 0
        for field_type, field_size, count in zip(types, sizes, counts):
            offsets.append(offset)
            base_format = format_map[(field_type, field_size)]
            formats.append(base_format if count == 1 else (base_format, count))
            offset += field_size * count
        dtype = np.dtype({
            "names": fields,
            "formats": formats,
            "offsets": offsets,
            "itemsize": offset,
        })
        cloud = np.frombuffer(stream.read(point_count * offset), dtype=dtype, count=point_count)

    points = np.column_stack((
        cloud["x"].astype(np.float64),
        cloud["y"].astype(np.float64),
        cloud["z"].astype(np.float64),
    ))
    return points[np.isfinite(points).all(axis=1)]


def cloud_to_numpy(message):
    """Convert a PointCloud2 with float32 XYZ fields to finite XYZ points."""
    offsets = {field.name: field.offset for field in message.fields}
    if not all(name in offsets for name in ("x", "y", "z")):
        return np.empty((0, 3), dtype=np.float64)
    endian = ">" if message.is_bigendian else "<"
    cloud = np.frombuffer(message.data, dtype=np.dtype({
        "names": ["x", "y", "z"],
        "formats": [endian + "f4"] * 3,
        "offsets": [offsets["x"], offsets["y"], offsets["z"]],
        "itemsize": message.point_step,
    }), count=message.width * message.height)
    points = np.column_stack((
        cloud["x"].astype(np.float64),
        cloud["y"].astype(np.float64),
        cloud["z"].astype(np.float64),
    ))
    return points[np.isfinite(points).all(axis=1)]


def voxel_downsample(points, voxel_size):
    if len(points) == 0:
        return points
    keys = np.floor(points / voxel_size).astype(np.int32)
    _, indices = np.unique(keys, axis=0, return_index=True)
    return points[indices]


def pose_to_matrix(pose):
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat([
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
    ]).as_matrix()
    transform[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return transform


def transform_points(points, transform):
    return points @ transform[:3, :3].T + transform[:3, 3]


def rigid_transform(source, target):
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    u, _, vt = np.linalg.svd((source - source_center).T @ (target - target_center))
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0.0:
        vt[-1, :] *= -1.0
        rotation = vt.T @ u.T
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = target_center - rotation @ source_center
    return result


def run_icp(source, target_tree, initial_transform, max_distance):
    """Migrated point-to-point ICP loop from the reference localizer."""
    transform = initial_transform.copy()
    inlier_count, rmse = 0, math.inf
    for _ in range(35):
        transformed = transform_points(source, transform)
        distances, indices = target_tree.query(transformed, distance_upper_bound=max_distance)
        valid = np.isfinite(distances)
        if np.count_nonzero(valid) < 60:
            return transform, math.inf, int(np.count_nonzero(valid))
        source_matches = transformed[valid]
        target_matches = target_tree.data[indices[valid]]
        delta = rigid_transform(source_matches, target_matches)
        transform = delta @ transform
        inlier_count = len(source_matches)
        rmse = float(np.sqrt(np.mean(distances[valid] ** 2)))
        if (np.linalg.norm(delta[:3, 3]) < 0.001 and
                Rotation.from_matrix(delta[:3, :3]).magnitude() < 0.001):
            break
    return transform, rmse, inlier_count


class PcdIcpLocalizer(Node):
    def __init__(self):
        super().__init__("pcd_icp_localizer")
        defaults = {
            "map_file": "/home/henry/go2_real_ws/maps/real_site/map_1.pcd",
            "map_frame": "map", "local_frame": "camera_init", "body_frame": "body",
            "odometry_topic": "/Odometry", "registered_cloud_topic": "/cloud_registered",
            "initialpose_topic": "/initialpose", "map_cloud_topic": "/localization/map_cloud",
            "aligned_cloud_topic": "/localization/aligned_cloud", "pose_topic": "/localization/pose",
            "map_voxel_size": 0.15, "scan_voxel_size": 0.10,
            "max_correspondence_distance": 1.0, "localization_period": 1.0,
            "maximum_accepted_rmse": 0.45, "scan_history_size": 15,
            "auto_initialize": False, "auto_initialize_delay": 10.0,
            "initial_x": 0.0, "initial_y": 0.0, "initial_yaw": 0.0,
            "publish_map_to_local_tf": True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        parameter = lambda name: self.get_parameter(name).value
        self.map_frame, self.local_frame, self.body_frame = (
            parameter("map_frame"), parameter("local_frame"), parameter("body_frame"))
        self.scan_voxel = float(parameter("scan_voxel_size"))
        self.max_distance = float(parameter("max_correspondence_distance"))
        self.localization_period = float(parameter("localization_period"))
        self.maximum_rmse = float(parameter("maximum_accepted_rmse"))
        self.scan_history = deque(maxlen=int(parameter("scan_history_size")))
        self.auto_initial_pending = bool(parameter("auto_initialize"))
        self.auto_initial_not_before = time.monotonic() + float(parameter("auto_initialize_delay"))
        self.initial_x, self.initial_y, self.initial_yaw = (
            float(parameter("initial_x")), float(parameter("initial_y")), float(parameter("initial_yaw")))
        self.publish_tf = bool(parameter("publish_map_to_local_tf"))

        map_file = parameter("map_file")
        self.get_logger().info(f"Loading PCD map: {map_file}")
        self.map_points = voxel_downsample(load_binary_pcd(map_file), float(parameter("map_voxel_size")))
        self.map_tree = cKDTree(self.map_points)
        self.get_logger().info(f"Loaded {len(self.map_points)} downsampled map points")

        self.map_to_local = None
        self.local_to_body = None
        self.last_localization_time = 0.0
        self.tf_callback_group = MutuallyExclusiveCallbackGroup()
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_publisher = self.create_publisher(PointCloud2, parameter("map_cloud_topic"), map_qos)
        self.aligned_publisher = self.create_publisher(
            PointCloud2, parameter("aligned_cloud_topic"), qos_profile_sensor_data)
        self.pose_publisher = self.create_publisher(PoseWithCovarianceStamped, parameter("pose_topic"), 10)
        self.create_subscription(Odometry, parameter("odometry_topic"), self.on_odometry, 20)
        self.create_subscription(PointCloud2, parameter("registered_cloud_topic"), self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, parameter("initialpose_topic"),
                                 self.on_initial_pose, 10)
        self.broadcaster = TransformBroadcaster(self)
        self.create_timer(0.05, self.broadcast_transform,
                          callback_group=self.tf_callback_group)
        self.create_timer(2.0, self.publish_map)
        self.create_timer(0.5, self.try_auto_initialize)
        self.get_logger().info(
            f"Waiting for {parameter('odometry_topic')} and {parameter('initialpose_topic')}; "
            f"FAST-LIO owns {self.local_frame} -> {self.body_frame}, this node owns "
            f"{self.map_frame} -> {self.local_frame}" if self.publish_tf else
            "Map-to-local TF publication disabled")

    def on_odometry(self, message):
        self.local_to_body = pose_to_matrix(message.pose.pose)

    def try_auto_initialize(self):
        if (not self.auto_initial_pending or self.local_to_body is None or
                time.monotonic() < self.auto_initial_not_before):
            return
        message = PoseWithCovarianceStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.map_frame
        message.pose.pose.position.x = self.initial_x
        message.pose.pose.position.y = self.initial_y
        message.pose.pose.orientation.z = math.sin(0.5 * self.initial_yaw)
        message.pose.pose.orientation.w = math.cos(0.5 * self.initial_yaw)
        self.auto_initial_pending = False
        self.on_initial_pose(message)
        self.get_logger().info(
            f"Automatic initial pose sent: x={self.initial_x:.3f}, "
            f"y={self.initial_y:.3f}, yaw={self.initial_yaw:.3f} rad")

    def on_initial_pose(self, message):
        if message.header.frame_id != self.map_frame:
            self.get_logger().warning(
                f"Ignoring initial pose in frame '{message.header.frame_id}'; "
                f"expected '{self.map_frame}'")
            return
        if self.local_to_body is None:
            self.get_logger().warning("Cannot initialize: FAST-LIO odometry has not arrived")
            return
        self.auto_initial_pending = False
        map_to_body_guess = pose_to_matrix(message.pose.pose)
        self.map_to_local = map_to_body_guess @ np.linalg.inv(self.local_to_body)
        self.scan_history.clear()
        self.get_logger().info("Initial pose received; ICP localization enabled")

    def on_cloud(self, message):
        if self.map_to_local is None or self.local_to_body is None:
            return
        current_scan = cloud_to_numpy(message)
        if len(current_scan) > 0:
            self.scan_history.append(current_scan)
        now = time.monotonic()
        if now - self.last_localization_time < self.localization_period:
            return
        self.last_localization_time = now
        if not self.scan_history:
            return
        source = voxel_downsample(np.concatenate(tuple(self.scan_history), axis=0), self.scan_voxel)
        if len(source) < 60:
            self.get_logger().warning(f"Too few scan points: {len(source)}")
            return
        result, rmse, inliers = run_icp(source, self.map_tree, self.map_to_local, self.max_distance)
        if not math.isfinite(rmse) or rmse > self.maximum_rmse:
            self.get_logger().warning(f"ICP rejected: rmse={rmse:.3f}, inliers={inliers}")
            return
        self.map_to_local = result
        header = Header(stamp=message.header.stamp, frame_id=self.map_frame)
        self.aligned_publisher.publish(point_cloud2.create_cloud_xyz32(
            header, transform_points(source, self.map_to_local).astype(np.float32)))
        self.publish_body_pose(message.header.stamp)
        self.get_logger().info(f"ICP accepted: rmse={rmse:.3f}, inliers={inliers}")

    def publish_map(self):
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.map_frame)
        self.map_publisher.publish(point_cloud2.create_cloud_xyz32(header, self.map_points.astype(np.float32)))

    def publish_body_pose(self, stamp):
        map_to_body = self.map_to_local @ self.local_to_body
        quaternion = Rotation.from_matrix(map_to_body[:3, :3]).as_quat()
        message = PoseWithCovarianceStamped()
        message.header.stamp, message.header.frame_id = stamp, self.map_frame
        message.pose.pose.position.x = float(map_to_body[0, 3])
        message.pose.pose.position.y = float(map_to_body[1, 3])
        message.pose.pose.position.z = float(map_to_body[2, 3])
        (message.pose.pose.orientation.x, message.pose.pose.orientation.y,
         message.pose.pose.orientation.z, message.pose.pose.orientation.w) = map(float, quaternion)
        message.pose.covariance[0] = message.pose.covariance[7] = 0.04
        message.pose.covariance[14] = 0.09
        message.pose.covariance[21] = message.pose.covariance[28] = 0.02
        message.pose.covariance[35] = 0.04
        self.pose_publisher.publish(message)

    def broadcast_transform(self):
        if not self.publish_tf or self.map_to_local is None:
            return
        quaternion = Rotation.from_matrix(self.map_to_local[:3, :3]).as_quat()
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = self.map_frame, self.local_frame
        transform.transform.translation.x = float(self.map_to_local[0, 3])
        transform.transform.translation.y = float(self.map_to_local[1, 3])
        transform.transform.translation.z = float(self.map_to_local[2, 3])
        (transform.transform.rotation.x, transform.transform.rotation.y,
         transform.transform.rotation.z, transform.transform.rotation.w) = map(float, quaternion)
        self.broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = PcdIcpLocalizer()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
