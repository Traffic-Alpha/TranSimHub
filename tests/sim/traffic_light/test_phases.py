import unittest

import pytest

from tests import JUNCTION
from tshub import (
    TrafficLightConfig,
    TSHub,
)
from tshub.sim.traffic_light.actions.base import is_green_phase

TLS = "htddj_gsndj"


class TestPhases(unittest.TestCase):
    def test_is_green_phase_excludes_partial_yellow(self):
        self.assertTrue(is_green_phase("GGGrrr"))
        self.assertFalse(is_green_phase("GGGyyyrrr"))
        self.assertFalse(is_green_phase("yyyrrr"))

    @pytest.mark.sumo
    def test_set_phase_duration_no_step_drift(self):
        with TSHub(
            JUNCTION,
            begin_time=0,
            end_time=120,
            step_length=1.0,
            traffic_light=TrafficLightConfig(
                ids=[TLS], action_type="set_phase_duration", min_green=5, init_green=10, yellow_time=3
            ),
        ) as env:
            _, info = env.reset(seed=1)
            self.assertEqual(info["ready"]["traffic_light"], [TLS])
            # Set phase 0 to 12s -> yellow 3s -> ready at t=15s (NOT t=16s!)
            env.step({"traffic_light": {TLS: 12}})
            ready_times = []
            for _ in range(35):
                _, info = env.step()
                if TLS in info["ready"]["traffic_light"]:
                    ready_times.append(info["time"])
                    env.step({"traffic_light": {TLS: 10}})
                    # Phase 1 (SUMO index 2) must run [15, 25) -> nextSwitch == 25.0
                    self.assertEqual(env.sumo.trafficlight.getPhase(TLS), 2)
                    self.assertAlmostEqual(env.sumo.trafficlight.getNextSwitch(TLS), 25.0, places=3)
                    break
            self.assertEqual(ready_times, [15.0])

    @pytest.mark.sumo
    def test_adjust_cycle_duration_updates_phase0_on_second_cycle(self):
        with TSHub(
            JUNCTION,
            begin_time=0,
            end_time=200,
            step_length=1.0,
            traffic_light=TrafficLightConfig(
                ids=[TLS], action_type="adjust_cycle_duration", min_green=5, init_green=10, yellow_time=3
            ),
        ) as env:
            env.reset(seed=1)
            ctrl = env.modules["traffic_light"].controllers[TLS]
            n = ctrl.num_green_phases
            # Cycle 1: all 10s green, yellow=3s each -> cycle length = n * 13
            env.step({"traffic_light": {TLS: [0] * n}})
            cycle1_end = n * 13
            for _ in range(cycle1_end - 1):
                _, info = env.step()
            self.assertIn(TLS, info["ready"]["traffic_light"])
            # Cycle 2: increase Phase 0 by +5s -> Phase 0 should now last 15s (not old 10s!)
            env.step({"traffic_light": {TLS: [5] + [0] * (n - 1)}})
            self.assertAlmostEqual(env.sumo.trafficlight.getNextSwitch(TLS), cycle1_end + 15.0, places=3)

    @pytest.mark.sumo
    def test_phase_tls_zero_yellow_time(self):
        with TSHub(
            JUNCTION,
            begin_time=0,
            end_time=60,
            step_length=1.0,
            traffic_light=TrafficLightConfig(
                ids=[TLS], action_type="choose_next_phase", yellow_time=0, decision_interval=5
            ),
        ) as env:
            env.reset(seed=1)
            obs, _ = env.step({"traffic_light": {TLS: 1}})
            self.assertEqual(env.sumo.trafficlight.getPhase(TLS), 1)
            self.assertEqual(obs["traffic_light"][TLS]["this_phase_index"], 1)
