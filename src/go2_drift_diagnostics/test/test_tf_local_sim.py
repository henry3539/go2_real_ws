"""Local TF-only simulation; it launches no navigation or robot component."""

import time
import unittest

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener


class LocalTfSimulationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("go2_drift_diagnostics_tf_test")
        cls.buffer = Buffer()
        cls.listener = TransformListener(cls.buffer, cls.node, spin_thread=False)
        cls.broadcaster = StaticTransformBroadcaster(cls.node)
        transform = TransformStamped()
        transform.header.stamp = cls.node.get_clock().now().to_msg()
        transform.header.frame_id = "map"
        transform.child_frame_id = "camera_init"
        transform.transform.translation.x = 1.0
        transform.transform.rotation.w = 1.0
        cls.broadcaster.sendTransform(transform)
        for _ in range(20):
            rclpy.spin_once(cls.node, timeout_sec=.05)
            if cls.buffer.can_transform("map", "camera_init", Time()):
                break
            time.sleep(.01)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_latest_tf_query_succeeds(self):
        transform = self.buffer.lookup_transform("map", "camera_init", Time())
        self.assertEqual(transform.child_frame_id, "camera_init")
        self.assertAlmostEqual(transform.transform.translation.x, 1.0)

    def test_missing_tf_query_is_observable_failure(self):
        with self.assertRaises(TransformException):
            self.buffer.lookup_transform("map", "body", Time())
