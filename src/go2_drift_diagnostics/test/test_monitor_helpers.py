import sys
import unittest

sys.path.insert(0, "src/go2_drift_diagnostics")

from go2_drift_diagnostics.clock_monitor import parse_tracking
from go2_drift_diagnostics.common import percentile
from go2_drift_diagnostics.tcp_bridge_monitor import parse_ss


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
