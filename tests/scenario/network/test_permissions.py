import unittest

from tshub.scenario.network.buildings import _to_int
from tshub.scenario.network.movements import is_signal_lane


class TestPermissions(unittest.TestCase):
    def test_network_is_signal_lane_and_buildings_to_int(self):
        self.assertTrue(is_signal_lane(["bus", "pedestrian"]))
        self.assertTrue(is_signal_lane(["bus", "truck", "pedestrian"]))  # disallow="passenger"
        self.assertFalse(is_signal_lane(["pedestrian"]))
        self.assertTrue(is_signal_lane([]))

        self.assertIsNone(_to_int("inf"))
        self.assertIsNone(_to_int("-inf"))
        self.assertIsNone(_to_int("0"))
        self.assertIsNone(_to_int("-3"))
        self.assertEqual(_to_int("5"), 5)
