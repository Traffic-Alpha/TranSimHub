"""
@Author: WANG Maonan
@Date: 2026-08-11 10:00:00
@Description: 车道/路段级交通状态 (tshub.sim.road: LaneModule / EdgeModule) 的单元测试.
用假的 sumo connection 喂订阅结果, 不需要真的启动 SUMO.
@LastEditTime: 2026-11-12
"""

import unittest

import traci.constants as tc

from tshub.scenario.network import NetworkConfig
from tshub.sim.clock import SimClock
from tshub.sim.road import EdgeModule, LaneModule


class FakeLaneAPI:
    def __init__(self, lanes):
        self._lanes = lanes  # {lane_id: max_speed}
        self.subscribed = []
        self.results = {}

    def getIDList(self):
        return list(self._lanes)

    def getMaxSpeed(self, lane_id):
        return self._lanes[lane_id]

    def subscribe(self, lane_id, var_ids):
        self.subscribed.append(lane_id)

    def getAllSubscriptionResults(self):
        return self.results


class FakeEdgeAPI:
    def __init__(self, edges):
        self._edges = edges  # {edge_id: n_lanes}
        self.subscribed = []
        self.results = {}

    def getIDList(self):
        return list(self._edges)

    def getLaneNumber(self, edge_id):
        return self._edges[edge_id]

    def subscribe(self, edge_id, var_ids):
        self.subscribed.append(edge_id)

    def getAllSubscriptionResults(self):
        return self.results


class FakeSumo:
    def __init__(self, lanes, edges=None):
        self.lane = FakeLaneAPI(lanes)
        self.edge = FakeEdgeAPI(edges or {})


def result(mean_speed, occupancy, halting, count):
    """一个对象的订阅结果, key 与 traci.constants 一致"""
    return {
        tc.LAST_STEP_MEAN_SPEED: mean_speed,
        tc.LAST_STEP_OCCUPANCY: occupancy,
        tc.LAST_STEP_VEHICLE_HALTING_NUMBER: halting,
        tc.LAST_STEP_VEHICLE_NUMBER: count,
    }


class TestLaneModule(unittest.TestCase):
    def _build(self, lanes=None, with_internal=False):
        sumo = FakeSumo(
            lanes
            or {
                "E0_0": 13.89,
                "E0_1": 13.89,
                ":J1_0_0": 13.89,  # 路口内部车道
            }
        )
        return LaneModule(sumo, SimClock(), NetworkConfig(with_internal=with_internal)), sumo

    def test_skips_internal_lanes_by_default(self):
        module, sumo = self._build()
        self.assertEqual(set(module.roads), {"E0_0", "E0_1"})
        self.assertEqual(set(sumo.lane.subscribed), {"E0_0", "E0_1"})

    def test_with_internal_lanes(self):
        module, _ = self._build({"E0_0": 13.89, ":J1_0_0": 13.89}, with_internal=True)
        self.assertEqual(set(module.roads), {"E0_0", ":J1_0_0"})

    def test_empty_lane_is_free_flow(self):
        """空车道时 SUMO 返回的 mean_speed 就是限速, 拥堵指数应为 1.0 (自由流)."""
        module, sumo = self._build()
        sumo.lane.results = {"E0_0": result(13.89, 0.0, 0, 0)}
        module.advance()
        self.assertAlmostEqual(module.observe()["E0_0"]["speed_relative"], 1.0)

    def test_congested_lane(self):
        module, sumo = self._build()
        sumo.lane.results = {"E0_0": result(3.4725, 0.8, 5, 7)}
        module.advance()
        lane = module.observe()["E0_0"]
        self.assertAlmostEqual(lane["speed_relative"], 0.25)
        self.assertEqual(lane["halting_number"], 5)
        self.assertEqual(lane["vehicle_count"], 7)
        self.assertEqual(lane["kind"], "lane")

    def test_speed_factor_overspeed_is_clamped(self):
        """speedFactor 会让实际速度超过限速, 拥堵指数必须截断到 1.0."""
        module, sumo = self._build()
        sumo.lane.results = {"E0_0": result(14.414, 0.1, 0, 1)}
        module.advance()
        self.assertEqual(module.observe()["E0_0"]["speed_relative"], 1.0)

    def test_zero_max_speed_is_free_flow(self):
        module, sumo = self._build({"E0_0": 0.0})
        sumo.lane.results = {"E0_0": result(0.0, 0.0, 0, 0)}
        module.advance()
        self.assertEqual(module.observe()["E0_0"]["speed_relative"], 1.0)

    def test_missing_subscription_result_keeps_previous(self):
        """某一步没有该车道的订阅结果时, 保留上一步的值而不是崩溃."""
        module, sumo = self._build()
        sumo.lane.results = {"E0_0": result(3.4725, 0.8, 5, 7)}
        module.advance()
        module.observe()
        sumo.lane.results = {}
        module.advance()
        obs = module.observe()
        self.assertAlmostEqual(obs["E0_0"]["speed_relative"], 0.25)
        self.assertAlmostEqual(obs["E0_1"]["speed_relative"], 1.0)  # 初始即自由流

    def test_read_only(self):
        module, _ = self._build()
        self.assertFalse(module.controllable)
        with self.assertRaises(TypeError):
            module.apply({"E0_0": 1})


class TestEdgeModule(unittest.TestCase):
    def _build(self):
        sumo = FakeSumo(
            lanes={"E0_0": 13.89, "E0_1": 11.11, "E1_0": 8.33},
            edges={"E0": 2, "E1": 1, ":J1_0": 1},
        )
        return EdgeModule(sumo, SimClock(), NetworkConfig()), sumo

    def test_skips_internal_edges_and_derives_max_speed(self):
        module, sumo = self._build()
        self.assertEqual(set(module.roads), {"E0", "E1"})
        self.assertEqual(set(sumo.edge.subscribed), {"E0", "E1"})
        # traci.edge 没有 getMaxSpeed, 限速取其车道限速的最大值
        self.assertAlmostEqual(module.max_speed["E0"], 13.89)
        self.assertAlmostEqual(module.max_speed["E1"], 8.33)

    def test_congested_edge(self):
        module, sumo = self._build()
        sumo.edge.results = {"E0": result(6.945, 0.5, 3, 6)}
        module.advance()
        edge = module.observe()["E0"]
        self.assertAlmostEqual(edge["speed_relative"], 0.5)
        self.assertEqual(edge["kind"], "edge")


if __name__ == "__main__":
    unittest.main()
