import unittest

from tshub.scenario.detectors.placement import _adjust_length


class TestLength(unittest.TestCase):
    def test_detector_short_lane_positive_length(self):
        self.assertGreater(_adjust_length(requested_length=50.0, distance_to_tls=5.0, lane_length=2.0), 0.0)
