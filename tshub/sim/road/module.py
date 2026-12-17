"""
@Author: WANG Maonan
@Date: 2026-08-11 10:00:00
@Description: 车道 / 路段交通状态模块 (只读), obs['lane'] / obs['edge'] = {id: RoadState}
车道和路段在仿真过程中不变, 创建时订阅一次, 之后每步一次 getAllSubscriptionResults 拿到全网.
输出实时限速与交通状态。长度、原始限速与车道组成见 scenario.network。
LastEditTime: 2026-11-25
"""

import logging

import traci.constants as tc

from tshub.sim.base_module import BaseModule, state_dict
from tshub.sim.road.state import SUBSCRIPTION, RoadState

logger = logging.getLogger(__name__)


class _RoadModule(BaseModule):
    kind = ""

    def __init__(self, sumo, clock, config, seed=None) -> None:
        super().__init__(sumo, clock, config, seed)
        self.domain = getattr(sumo, self.kind)  # sumo.lane / sumo.edge
        self.roads: dict[str, RoadState] = {}
        self.max_speed: dict[str, float] = {}  # 限速, 只用于计算 speed_relative
        for road_id in self.domain.getIDList():
            if not config.with_internal and road_id.startswith(":"):
                continue  # 路口内部
            self.max_speed[road_id] = self._max_speed(road_id)
            # 初始视作自由流 (空路时 SUMO 的平均速度就是限速)
            self.roads[road_id] = RoadState(
                id=road_id,
                kind=self.kind,
                mean_speed=self.max_speed[road_id],
                max_speed=self.max_speed[road_id],
            )
            self.domain.subscribe(
                road_id, list(SUBSCRIPTION) + ([tc.VAR_MAXSPEED] if self.kind == "lane" else [])
            )
        self.advance()
        logger.info(f"SIM: Subscribe {len(self.roads)} {self.kind}s.")

    def _max_speed(self, road_id: str) -> float:
        raise NotImplementedError

    def advance(self):
        results = self.domain.getAllSubscriptionResults()
        for road_id, state in self.roads.items():
            if road_id in results:
                values = results[road_id]
                if self.kind == "lane":
                    self.max_speed[road_id] = values.get(tc.VAR_MAXSPEED, self.max_speed[road_id])
                else:
                    self.max_speed[road_id] = self._max_speed(road_id)
                state.update(values, self.max_speed[road_id])

    def observe(self):
        return {road_id: state_dict(state) for road_id, state in self.roads.items()}


class LaneModule(_RoadModule):
    name = kind = "lane"

    def _max_speed(self, lane_id: str) -> float:
        return self.sumo.lane.getMaxSpeed(lane_id)


class EdgeModule(_RoadModule):
    name = kind = "edge"

    def __init__(self, sumo, clock, config, seed=None, *, lane_module=None):
        self.lanes = {}
        self.limits = lane_module.max_speed if lane_module else {}
        self.extra_lanes = set()
        for edge in sumo.edge.getIDList():
            if not config.with_internal and edge.startswith(":"):
                continue
            self.lanes[edge] = [f"{edge}_{i}" for i in range(sumo.edge.getLaneNumber(edge))]
            for lane in self.lanes[edge]:
                if lane not in self.limits:
                    self.extra_lanes.add(lane)
                    self.limits[lane] = sumo.lane.getMaxSpeed(lane)
                    sumo.lane.subscribe(lane, [tc.VAR_MAXSPEED])
        super().__init__(sumo, clock, config, seed)

    def advance(self):
        # LaneModule advances first. Only subscribe separately to lanes it omits.
        if self.extra_lanes:
            results = self.sumo.lane.getAllSubscriptionResults()
            for lane in self.extra_lanes:
                self.limits[lane] = results.get(lane, {}).get(tc.VAR_MAXSPEED, self.limits[lane])
        super().advance()

    def _max_speed(self, edge_id: str) -> float:
        return max((self.limits[lane] for lane in self.lanes[edge_id]), default=0.0)
