import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, "src/go2_drift_diagnostics")

from go2_drift_diagnostics.clock_monitor import parse_tracking
from go2_drift_diagnostics.common import BoundedWorker, percentile
from go2_drift_diagnostics.localization_monitor import TfStatistics, distance, quaternion_angle
from go2_drift_diagnostics.tcp_bridge_monitor import parse_ss
from go2_drift_diagnostics.topic_delay_monitor import timing_flags
from go2_drift_diagnostics.analyze_experiment import analyze


class MonitorHelperTest(unittest.TestCase):
    def test_chrony_units_are_normalized(self):
        parsed = parse_tracking("Reference ID    : 10.0.0.1\nLast offset     : +2.500 milliseconds\nRMS offset      : 12.0 microseconds\nRoot dispersion : 30.0 nanoseconds\nLeap status     : Normal")
        self.assertEqual(parsed["reference_id"], "10.0.0.1")
        self.assertAlmostEqual(parsed["last_offset_s"], .0025)
        self.assertAlmostEqual(parsed["rms_offset_s"], .000012)
        self.assertAlmostEqual(parsed["root_dispersion_s"], .00000003)

    def test_percentile_and_ss_parser(self):
        self.assertEqual(percentile([1, 2, 3], .5), 2)
        lines = "ESTAB 4 12 192.168.50.100:43000 192.168.50.101:5556 users:((\"bridge\",pid=12,fd=4))"
        result = parse_ss(lines, [5556, 5557, 5558])
        self.assertEqual(len(result), 1)
        self.assertEqual(result[0]["send_q"], "12")

    def test_tf_statistics_covers_success_failure_and_zero_stamp(self):
        statistics = TfStatistics("map_to_camera_init")
        statistics.record(10.0, success=False)
        statistics.record(11.0, tf_stamp=0.0, data_age_s=None, success=True)
        statistics.record(12.0, tf_stamp=11.8, data_age_s=.2, success=True)
        summary = statistics.summary()
        self.assertEqual(summary["success_count"], 2)
        self.assertEqual(summary["failure_count"], 1)
        self.assertEqual(summary["update_count"], 1)
        self.assertAlmostEqual(summary["p50_data_age_s"], .2)

    def test_pose_jump_math(self):
        self.assertAlmostEqual(distance((0, 0, 0), (3, 4, 0)), 5.0)
        self.assertAlmostEqual(quaternion_angle((0, 0, 0, 1), (0, 0, 1, 0)), 3.141592653589793)

    def test_timestamp_backwards_duplicate_and_interval_anomaly(self):
        interval, backwards, duplicate, anomalous = timing_flags(9.0, 10.0, 13.0, 10.0, 1.0)
        self.assertEqual(interval, 3.0)
        self.assertTrue(backwards)
        self.assertFalse(duplicate)
        self.assertTrue(anomalous)
        _, backwards, duplicate, _ = timing_flags(10.0, 10.0, 10.1, 10.0, 1.0)
        self.assertFalse(backwards)
        self.assertTrue(duplicate)

    def test_coalesced_worker_never_waits_for_callback(self):
        worker = BoundedWorker(max_pending=1, workers=1)
        completed = []
        self.assertTrue(worker.submit(lambda: (time.sleep(.15), "done")[1], lambda value, error: completed.append((value, error))))
        started = time.monotonic()
        self.assertFalse(worker.submit(lambda: "second", lambda value, error: completed.append((value, error))))
        self.assertLess(time.monotonic() - started, .05)
        time.sleep(.25)
        self.assertEqual(completed[0][0], "done")
        self.assertGreaterEqual(worker.status()["dropped"], 1)
        worker.close()

    def test_old_experiment_directory_can_be_analyzed(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            for directory in ("communication", "localization", "system"):
                (root / directory).mkdir()
            (root / "metadata.yaml").write_text("test_mode: wired\n", encoding="utf-8")
            (root / "communication" / "topic_delay.csv").write_text("timestamp,topic,header_age_s,interval_s\n1,/livox/lidar,0.1,0.1\n", encoding="utf-8")
            (root / "localization" / "events.csv").write_text("timestamp,elapsed_time,module,severity,event_type,description\n", encoding="utf-8")
            report = analyze(root)
            self.assertTrue(report.exists())
            self.assertIn("Data Insufficient", report.read_text(encoding="utf-8"))
