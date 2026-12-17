import math
import unittest

import numpy as np
import pytest

from tshub.sim.utils.log import dict_to_str
from tshub.sim.utils.trajectory import (
    cumulative_length,
    interpolate_in_time,
    point_at_distance,
    project_to_polyline,
    segment_headings,
    yaw_to_sumo_angle,
)


class TestTrajectory(unittest.TestCase):
    def test_interpolate_in_time_start_boundary_no_negative_wrap(self):
        times = [0.0, 1.0, 2.0]
        points = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)]
        headings = np.array([0.0, 0.0, 0.0])
        pos, heading, speed = interpolate_in_time(times, points, -5e-10, headings=headings)
        self.assertAlmostEqual(pos[0], 0.0, places=6)
        self.assertAlmostEqual(heading, 0.0, places=6)
        self.assertAlmostEqual(speed, 10.0, places=6)

    def test_point_at_distance_duplicate_endpoints(self):
        pts = [(0.0, 0.0), (0.0, 0.0), (0.0, 10.0), (0.0, 10.0)]
        cum = cumulative_length(pts)
        pos_start, h_start = point_at_distance(pts, cum, -2.0)
        self.assertAlmostEqual(h_start, math.pi / 2, places=6)
        self.assertAlmostEqual(pos_start[1], -2.0, places=6)
        pos_end, h_end = point_at_distance(pts, cum, 12.0)
        self.assertAlmostEqual(h_end, math.pi / 2, places=6)
        self.assertAlmostEqual(pos_end[1], 12.0, places=6)

    def test_trajectory_edge_cases(self):
        self.assertEqual(cumulative_length([]), [])
        headings = segment_headings([(0.0, 0.0), (10.0, 0.0), (0.0, 0.0)])
        self.assertTrue(all(math.isfinite(h) for h in headings))
        s, d, idx = project_to_polyline([(0.0, 0.0), (10.0, 0.0)], [0.0, 10.0], (5.0, 0.0), start_index=99)
        self.assertEqual(idx, 0)
        self.assertAlmostEqual(s, 5.0)
        self.assertAlmostEqual(d, 0.0)
        angle = yaw_to_sumo_angle(math.pi / 2 + 1e-16)
        self.assertGreaterEqual(angle, 0.0)
        self.assertLess(angle, 360.0)

    def test_dict_to_str_numpy(self):
        encoded = dict_to_str({"i": np.int64(3), "f": np.float32(1.5), "b": np.bool_(True)})
        self.assertIn('"i": 3', encoded)
        self.assertIn('"b": true', encoded)


def test_interpolation_holds_position_and_heading_outside_interval():
    points = [(0, 0), (0, 1), (0, 1)]
    times = [0, 1, 2]
    assert interpolate_in_time(times, points, -1) == ((0, 0), 0, 0)
    assert interpolate_in_time(times, points, 3) == ((0, 1), math.pi / 2, 0)
    assert interpolate_in_time(times, points, 3, [0, 1, 2]) == ((0, 1), 2, 0)
    for args in [([], [], 0), ([0], points, 0), (times, points, 0, [0])]:
        with pytest.raises(ValueError):
            interpolate_in_time(*args)
