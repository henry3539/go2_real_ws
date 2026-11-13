"""Filter PointCloud2 messages without assuming their field layout is compact."""

import array
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


_POINT_FIELD_DTYPES = {
    PointField.INT8: np.dtype('i1'),
    PointField.UINT8: np.dtype('u1'),
    PointField.INT16: np.dtype('i2'),
    PointField.UINT16: np.dtype('u2'),
    PointField.INT32: np.dtype('i4'),
    PointField.UINT32: np.dtype('u4'),
    PointField.FLOAT32: np.dtype('f4'),
    PointField.FLOAT64: np.dtype('f8'),
}


def validate_layout(message):
    """Validate PointCloud2 storage and return its named fields by name.

    Fields intentionally do not need to be offset-sorted or non-overlapping:
    PointCloud2 permits aliases and padding, and only x/y/z are interpreted.
    """
    if message.width < 0 or message.height < 0:
        raise ValueError('PointCloud2 width and height must be non-negative')
    if message.point_step <= 0:
        raise ValueError('PointCloud2 point_step must be positive')
    if message.row_step < message.width * message.point_step:
        raise ValueError('PointCloud2 row_step is smaller than width * point_step')
    if len(message.data) < message.row_step * message.height:
        raise ValueError('PointCloud2 data is shorter than height * row_step')

    fields_by_name = {}
    for field in message.fields:
        datatype = _POINT_FIELD_DTYPES.get(field.datatype)
        if datatype is None:
            raise ValueError(f'PointCloud2 field {field.name!r} has unsupported datatype {field.datatype}')
        if field.count <= 0:
            raise ValueError(f'PointCloud2 field {field.name!r} has non-positive count')
        if field.offset < 0 or field.offset + field.count * datatype.itemsize > message.point_step:
            raise ValueError(
                f'PointCloud2 field {field.name!r} does not fit within point_step={message.point_step}')
        if field.name in {'x', 'y', 'z'}:
            if field.name in fields_by_name:
                raise ValueError(f'PointCloud2 has duplicate required field {field.name!r}')
            fields_by_name[field.name] = field

    missing = {'x', 'y', 'z'} - fields_by_name.keys()
    if missing:
        raise ValueError('required x, y, z fields are missing: ' + ', '.join(sorted(missing)))
    return fields_by_name


def field_values(message, field):
    """Read a scalar PointField using its declared offset and storage strides."""
    if message.width == 0 or message.height == 0:
        return np.empty(0, dtype=np.float64)

    byte_order = '>' if message.is_bigendian else '<'
    datatype = _POINT_FIELD_DTYPES[field.datatype].newbyteorder(byte_order)
    values = np.ndarray(
        shape=(message.height, message.width, field.count),
        dtype=datatype,
        buffer=message.data,
        offset=field.offset,
        strides=(message.row_step, message.point_step, datatype.itemsize),
    )
    # x/y/z are scalar by convention. If a producer declares count > 1, use
    # the first element for geometry while retaining all elements in output data.
    return values[..., 0].reshape(-1)


def filter_indices(x, y, z, remove_invalid, leaf, height_enabled, minimum, maximum):
    """Return input-order indices of points that pass height and voxel filters."""
    if not math.isfinite(leaf) or leaf < 0.0:
        raise ValueError('voxel_leaf_size must be finite and non-negative')
    if height_enabled and (
            not math.isfinite(minimum) or not math.isfinite(maximum) or minimum > maximum):
        raise ValueError('height range must be finite with min_height <= max_height')

    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    z = np.asarray(z, dtype=np.float64)
    mask = np.ones(x.size, dtype=bool)
    if remove_invalid:
        mask &= np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    if height_enabled:
        mask &= (z >= minimum) & (z <= maximum)

    indices = np.flatnonzero(mask)
    if leaf > 0.0 and indices.size:
        finite = np.isfinite(x[indices]) & np.isfinite(y[indices]) & np.isfinite(z[indices])
        finite_indices = np.flatnonzero(finite)
        keep = ~finite
        if finite_indices.size:
            voxel_indices = np.floor(np.column_stack((
                x[indices][finite], y[indices][finite], z[indices][finite])) / leaf
            ).astype(np.int64)
            _, first_indices = np.unique(voxel_indices, axis=0, return_index=True)
            keep[finite_indices[np.sort(first_indices)]] = True
        indices = indices[keep]
    return indices


def output_cloud(message, indices, x, y, z):
    """Build an output cloud while preserving every selected input point byte."""
    total_points = message.width * message.height
    output = PointCloud2()
    output.header = message.header
    output.fields = list(message.fields)
    output.is_bigendian = message.is_bigendian
    output.point_step = message.point_step

    if indices.size == total_points:
        # No points were removed, including any organized-cloud row padding.
        output.height = message.height
        output.width = message.width
        output.row_step = message.row_step
        output.data = array.array('B', message.data)
    else:
        # Filtering makes an organized layout ambiguous. Keep complete point
        # records and emit one contiguous row with the original point_step.
        output.height = 1
        output.width = int(indices.size)
        output.row_step = output.width * output.point_step
        raw_data = memoryview(message.data)
        packed = bytearray(output.row_step)
        for output_index, input_index in enumerate(indices):
            row, column = divmod(int(input_index), message.width)
            source_start = row * message.row_step + column * message.point_step
            target_start = output_index * message.point_step
            packed[target_start:target_start + message.point_step] = raw_data[
                source_start:source_start + message.point_step]
        output.data = array.array('B', packed)

    if indices.size:
        output.is_dense = bool(np.all(
            np.isfinite(x[indices]) & np.isfinite(y[indices]) & np.isfinite(z[indices])))
    else:
        output.is_dense = True
    return output


class PointCloudFilter(Node):
    def __init__(self):
        super().__init__('go2_pointcloud_filter')
        self.declare_parameter('input_topic', '/cloud_registered')
        self.declare_parameter('output_topic', '/go2/points_filtered')
        self.declare_parameter('expected_frame_id', 'camera_init')
        self.declare_parameter('remove_invalid_points', True)
        self.declare_parameter('voxel_leaf_size', 0.05)
        self.declare_parameter('height_filter_enabled', False)
        self.declare_parameter('min_height', -1.0)
        self.declare_parameter('max_height', 1.0)

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.expected_frame_id = self.get_parameter('expected_frame_id').value
        self.publisher = self.create_publisher(PointCloud2, self.output_topic, 10)
        self.subscription = self.create_subscription(
            PointCloud2, self.input_topic, self.process_cloud, qos_profile_sensor_data)
        self.last_report_time = self.get_clock().now()
        self.get_logger().info(
            f'Subscribing {self.input_topic} (expected frame {self.expected_frame_id}); '
            f'publishing {self.output_topic}')

    def process_cloud(self, message):
        callback_start = time.monotonic()
        if message.header.frame_id != self.expected_frame_id:
            self.get_logger().error(
                f'Dropping cloud with frame_id={message.header.frame_id!r}; '
                f'expected {self.expected_frame_id!r}')
            return
        try:
            fields_by_name = validate_layout(message)
            x = field_values(message, fields_by_name['x'])
            y = field_values(message, fields_by_name['y'])
            z = field_values(message, fields_by_name['z'])
            indices = filter_indices(
                x, y, z,
                bool(self.get_parameter('remove_invalid_points').value),
                float(self.get_parameter('voxel_leaf_size').value),
                bool(self.get_parameter('height_filter_enabled').value),
                float(self.get_parameter('min_height').value),
                float(self.get_parameter('max_height').value),
            )
            output = output_cloud(message, indices, x, y, z)
        except (AssertionError, KeyError, TypeError, ValueError, OverflowError) as error:
            self.get_logger().error(f'Dropping cloud: {error}')
            return

        self.publisher.publish(output)

        now = self.get_clock().now()
        if (now - self.last_report_time).nanoseconds >= 5_000_000_000:
            stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            now_ns = now.nanoseconds
            self.get_logger().info(
                f'PointCloud diagnostic: points {message.width * message.height} -> {indices.size}; '
                f'frame_id={output.header.frame_id}; '
                f'header_age_ms={(now_ns - stamp_ns) / 1_000_000:.1f} '
                f'(ROS clock minus source stamp); '
                f'callback_ms={(time.monotonic() - callback_start) * 1000:.1f}')
            self.last_report_time = now


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
