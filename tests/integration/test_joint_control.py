"""TSHub 的核心行为 (需要 SUMO): 信号灯动作与 obs, 种子, movement, 轨迹跟踪."""

import math
import unittest

import pytest

from tests import JUNCTION
from tshub import AircraftConfig, Spawn, TrafficLightConfig, TSHub, VehicleConfig
from tshub.sim.vehicle import Waypoints
from tshub.sim.vehicle.actions.tracking import BicycleParams, Plan
from tshub.sim.vehicle.actions.tracking.bicycle import BicycleTracker

TLS = "htddj_gsndj"


def make_env(action_type="choose_next_phase", begin_time=0, **kwargs):
    return TSHub(
        JUNCTION,
        begin_time=begin_time,
        end_time=begin_time + 300,
        traffic_light=TrafficLightConfig(ids=[TLS], action_type=action_type, decision_interval=5),
        **kwargs,
    )


class TestTrafficLight(unittest.TestCase):
    @pytest.mark.sumo
    def test_obs_lists_are_not_mutated(self):
        with make_env() as env:
            obs, _ = env.reset(seed=1)
            for _ in range(40):
                previous = obs["traffic_light"][TLS]
                snapshot = {k: list(v) for k, v in previous.items() if isinstance(v, list)}
                obs, _ = env.step()
                for name, values in snapshot.items():
                    self.assertEqual(previous[name], values, name)

    @pytest.mark.sumo
    def test_phase_action_sets_sumo_phase(self):
        with make_env() as env:
            env.reset(seed=1)
            # 新方案从第 0 个绿灯开始, 与 phase_index 一致
            self.assertEqual(env.sumo.trafficlight.getPhase(TLS), 0)
            obs, _ = env.step({"traffic_light": {TLS: 1}})
            self.assertIn("y", env.sumo.trafficlight.getRedYellowGreenState(TLS))
            for _ in range(4):
                obs, _ = env.step()
            self.assertEqual(env.sumo.trafficlight.getPhase(TLS), 1)
            self.assertEqual(obs["traffic_light"][TLS]["this_phase_index"], 1)

    @pytest.mark.sumo
    def test_permissive_green_gets_yellow(self):
        with make_env() as env:
            env.reset(seed=1)
            controller = env.modules["traffic_light"].controllers[TLS]
            phases = env.sumo.trafficlight.getAllProgramLogics(TLS)[0].phases
            for (i, j), k in controller.yellow_dict.items():
                for a, b, y in zip(phases[i].state, phases[j].state, phases[k].state):
                    if a in "Gg" and b in "rRs":
                        self.assertEqual(y, "y")

    @pytest.mark.sumo
    def test_rejected_when_not_ready(self):
        with make_env() as env:
            env.reset(seed=1)
            _, info = env.step({"traffic_light": {TLS: 1}})
            self.assertEqual(info["rejected"]["traffic_light"], [])
            _, info = env.step({"traffic_light": {TLS: 0}})  # 还在黄灯 + decision_interval 内
            self.assertEqual(info["rejected"]["traffic_light"], [TLS])

    @pytest.mark.sumo
    def test_duration_action_with_begin_time(self):
        with make_env("adjust_cycle_duration", begin_time=1000) as env:
            _, info = env.reset(seed=1)
            self.assertEqual(info["ready"]["traffic_light"], [TLS])
            env.step(
                {"traffic_light": {TLS: [0] * env.modules["traffic_light"].controllers[TLS].num_green_phases}}
            )
            _, info = env.step()
            self.assertEqual(info["ready"]["traffic_light"], [])  # 下一次在一个周期之后, 而不是每一步都可以

    @pytest.mark.sumo
    def test_occupancy_is_fraction_and_movements_match_network(self):
        with make_env() as env:
            obs, _ = env.reset(seed=1)
            for _ in range(100):
                obs, _ = env.step()
            self.assertTrue(all(0 <= o <= 1 for o in obs["traffic_light"][TLS]["last_step_occupancy"]))
            self.assertEqual(env.network.tls[TLS].movement_ids, obs["traffic_light"][TLS]["movement_ids"])


class TestSeeds(unittest.TestCase):
    def _gusts(self, env, seed=None):
        obs, info = env.reset(seed=seed)
        for _ in range(20):
            obs, info = env.step()
        return obs["aircraft"]["a"]["position"], info["seed"]

    @pytest.mark.sumo
    def test_reset_seed(self):
        aircraft = {"a": AircraftConfig(position=(0, 0, 50), dynamics_params={"gust_std": 2.0})}
        with TSHub(JUNCTION, aircraft=aircraft) as env:
            first, seed = self._gusts(env, seed=5)
            self.assertEqual(seed, 5)
            self.assertEqual(self._gusts(env, seed=5)[0], first)
            second, next_seed = self._gusts(env)  # 不给 seed: 由 5 派生新的种子
            self.assertNotEqual(next_seed, 5)
            self.assertNotEqual(second, first)
        with TSHub(JUNCTION, aircraft=aircraft) as env:
            self._gusts(env, seed=5)
            self.assertEqual(self._gusts(env)[0], second)  # 同样的序列可以复现


class TestWaypoints(unittest.TestCase):
    def test_replaced_plan_restarts_projection(self):
        tracker = BicycleTracker(length=5.0, **BicycleParams().__dict__)
        tracker.reset((0.0, 0.0, 0.0), 10.0)
        long_plan = Plan(Waypoints([(10.0 * i, 0.0) for i in range(1, 30)], dt=1.0), 0.0, (0.0, 0.0, 0.0))
        for k in range(50):
            tracker.step(long_plan, k * 0.1, 0.1)
        self.assertGreater(tracker._search_index, 3)
        # 新轨迹只有 3 段, 从车辆当前位置开始: 投影应从新轨迹的第一段开始
        x, y, _ = tracker._front()
        short = Plan(Waypoints([(x + 10, y), (x + 20, y), (x + 30, y)], dt=1.0), 5.0, (x, y, 0.0))
        tracker.step(short, 5.0, 0.1)
        self.assertLessEqual(tracker._search_index, 1)

    @pytest.mark.sumo
    def test_vehicle_waypoints_in_env(self):
        spawn = {"cav": Spawn(route=["29257863#2", "29257863#5"], depart_speed="5")}
        with TSHub(JUNCTION, step_length=0.1, vehicle=VehicleConfig(spawn=spawn)) as env:
            obs, info = env.reset(seed=1)
            while "cav" not in info["ready"]["vehicle"]:
                obs, info = env.step()
            for _ in range(30):  # MPC 式每一步都给新的轨迹
                x, y = obs["vehicle"]["cav"]["position"]
                obs, info = env.step({"vehicle": {"cav": Waypoints([(5, 0), (10, 0)], dt=1.0, frame="body")}})
            self.assertLess(obs["vehicle"]["cav"]["plan_progress"]["lateral_error"], 1.0)
            self.assertTrue(math.isfinite(obs["vehicle"]["cav"]["speed"]))


if __name__ == "__main__":
    unittest.main()
