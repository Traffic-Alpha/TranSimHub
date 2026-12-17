import unittest

import traci.constants as tc

from tshub.sim.traffic_light.module import TrafficLightModule


class TestMovements(unittest.TestCase):
    def test_movement_data_excludes_empty_detector_sentinel(self):
        raw = {
            "e2det--J0--E0--E0_0--s": {tc.LAST_STEP_MEAN_SPEED: 10.0, tc.LAST_STEP_VEHICLE_ID_LIST: ("v0",)},
            "e2det--J0--E0--E0_1--s": {tc.LAST_STEP_MEAN_SPEED: -1.0, tc.LAST_STEP_VEHICLE_ID_LIST: ()},
        }
        res = TrafficLightModule._movement_data(raw)
        self.assertAlmostEqual(res["J0"]["E0--s"]["last_step_mean_speed"], 10.0, places=6)
