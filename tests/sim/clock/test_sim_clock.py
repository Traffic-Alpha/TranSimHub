"""SimClock and step-length independent timing of signals, aircraft and seeds."""

import math
import os
import unittest
from pathlib import Path

import pytest
import sumolib

from tests import JUNCTION

os.environ.setdefault("SUMO_HOME", str(Path(sumolib.__file__).parent.parent / "sumo"))
import logging

logger = logging.getLogger(__name__)

from tshub import TSHub  # noqa: E402
from tshub.sim.aircraft import Compass  # noqa: E402
from tshub.sim.clock import SimClock, to_ms  # noqa: E402
from tshub.sim.config import AircraftConfig, TrafficLightConfig  # noqa: E402

logging.getLogger("tshub").setLevel(logging.WARNING)
TLS = "htddj_gsndj"


def make_env(step_length, seed=1, end_time=60, **modules):
    return TSHub(JUNCTION, step_length=step_length, seed=seed, end_time=end_time, **modules)


def run(env, actions=None):
    """Step until end_time; returns the last (obs, info)."""
    obs, info = env.reset()
    truncated = False
    while not truncated:
        obs, info = env.step(actions(obs, info) if actions else {})
        truncated = info["done"]
    return obs, info


class TestSimClock(unittest.TestCase):
    def test_every_counts_in_seconds(self):
        clock = SimClock(step_ms=100)
        fired = []
        for now in range(0, 3001, 100):
            clock.now_ms = now
            if clock.every(1.0, start_s=0.5):
                fired.append(clock.time_s)
        self.assertEqual(fired, [0.5, 1.5, 2.5])
        # An interval that is not a multiple of the step fires on the first step after it.
        clock = SimClock(step_ms=300)
        fired = [t / 1000 for t in range(0, 3001, 300) if (setattr(clock, "now_ms", t) or clock.every(1.0))]
        self.assertEqual(fired, [0.0, 1.2, 2.1, 3.0])
        self.assertEqual(to_ms(0.1) * 3, to_ms(0.3))

    @pytest.mark.sumo
    def test_env_time_and_end(self):
        with make_env(0.1, end_time=2) as env:
            env.reset()
            self.assertEqual((env.clock.step_s, env.clock.time_s), (0.1, 0.0))
            _, info = run(env)
        self.assertEqual((info["time"], info["step"]), (2.0, 20))


class TestSignalTiming(unittest.TestCase):
    def switch_times(self, step_length):
        """next_or_not, switching at every decision: (time, phase) whenever SUMO changes phase."""
        changes = []
        with make_env(step_length, end_time=40, traffic_light=TrafficLightConfig([TLS])) as env:
            _, info = env.reset()
            truncated = False
            while not truncated:
                _, info = env.step(
                    {"traffic_light": {tls_id: 1 for tls_id in info["ready"]["traffic_light"]}}
                )
                truncated = info["done"]
                phase = env.sumo.trafficlight.getPhase(TLS)
                if not changes or changes[-1][1] != phase:
                    changes.append((round(info["time"], 3), phase))
        return changes

    @pytest.mark.sumo
    def test_same_signal_timing_for_any_step_length(self):
        coarse, fine = self.switch_times(1.0), self.switch_times(0.1)
        # Yellow 3 s, then green for the 5 s decision interval, at both step lengths.
        greens = [t for t, phase in fine if phase < 4]
        self.assertEqual(greens[:3], [3.0, 11.0, 19.0])
        self.assertEqual([p for _, p in coarse], [p for _, p in fine])
        self.assertEqual([t for t, p in coarse if p < 4], greens)

    @pytest.mark.sumo
    def test_yellow_ends_without_actions(self):
        with make_env(0.1, end_time=10, traffic_light=TrafficLightConfig([TLS])) as env:
            env.reset()
            env.step({"traffic_light": {TLS: 1}})  # switch: yellow
            self.assertGreaterEqual(env.sumo.trafficlight.getPhase(TLS), 4)
            truncated = False
            while not truncated:
                _, info = env.step({})  # no tls actions at all
                truncated = info["done"]
            self.assertLess(env.sumo.trafficlight.getPhase(TLS), 4)


class TestStepLength(unittest.TestCase):
    @pytest.mark.sumo
    def test_aircraft_moves_by_seconds(self):
        # 运动学模型没有惯性, 10 m/s 飞 10 s 正好 100 m; 两种步长都按同一个积分步 (substep) 积分
        aircraft = {"a1": AircraftConfig(position=(0, 0, 50), dynamics="kinematic")}
        ends = []
        for step in (1.0, 0.1):
            with make_env(step, end_time=10, aircraft=aircraft) as env:
                obs, _ = run(env, lambda obs, info: {"aircraft": {"a1": Compass(10, 0)}})
            ends.append(obs["aircraft"]["a1"]["position"])
        self.assertAlmostEqual(math.dist(ends[0][:2], (0, 0)), 100, places=6)
        self.assertAlmostEqual(math.dist(ends[1][:2], (0, 0)), 100, places=6)

    @pytest.mark.sumo
    def test_multirotor_independent_of_step_length(self):
        aircraft = {"a1": AircraftConfig(position=(0, 0, 50))}
        ends = []
        for step in (1.0, 0.1):
            with make_env(step, end_time=10, aircraft=aircraft) as env:
                obs, _ = run(env, lambda obs, info: {"aircraft": {"a1": Compass(10, 0)}})
            ends.append(obs["aircraft"]["a1"]["position"])
        self.assertLess(math.dist(ends[0], ends[1]), 1e-6)

    @pytest.mark.sumo
    def test_seed(self):
        def positions(seed):
            with make_env(1.0, seed=seed, end_time=60, vehicle=True) as env:
                obs, _ = run(env)
            return {k: v["position"] for k, v in obs["vehicle"].items()}

        self.assertEqual(positions(1), positions(1))
        self.assertNotEqual(positions(1), positions(2))


if __name__ == "__main__":
    unittest.main()
