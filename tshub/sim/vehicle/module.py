"""
@Author: WANG Maonan
@Date: 2023-08-23 15:25:52
@Description: 车辆模块, obs['vehicle'] = {vehicle_id: VehicleState}
+ 每一步跟随 SUMO 中车辆的进入和离开, 用订阅一次拿到所有车辆的状态;
+ 受控车辆 (见 VehicleConfig) 出现在 info['ready']['vehicle'] 中, 其余背景车由 SUMO 控制;
+ actions['vehicle'] = {vehicle_id: 指令}, 指令可以是:
    - dict: 行为级动作, 格式由 VehicleConfig.action_type 决定 (见 actions/), 只持续一个步长;
    - Waypoints: 轨迹跟踪, 持续执行到被新的指令替换, 走完后减速停车 (见 actions/waypoints.py, actions/tracking/);
    - Release (tshub.sim.Release): 交还给 SUMO;
  不在路网中或不受控的车辆的指令不执行, 记入 info['rejected']['vehicle'] (同步与受控判断见 tshub.sim.dynamic_module);
+ 轨迹跟踪的车辆用 moveToXY(keepRoute=2) 写入位姿: SUMO 会把它匹配到最近的车道上, 背景车照常跟驰和避让;
  经过路口转到 route 之外的 edge 时 SUMO 会自动更新 route, 交还时再重新规划到原来的终点.
LastEditTime: 2026-11-25
"""

import logging
import math
from typing import Any

import traci.constants as tc

from tshub.sim.dynamic_module import DynamicModule
from tshub.sim.utils.trajectory import (
    cumulative_length,
    point_at_distance,
    project_to_polyline,
    sumo_angle_to_yaw,
    yaw_to_sumo_angle,
)
from tshub.sim.vehicle.actions import (
    BEHAVIORS,
    TRACKERS,
    LaneActionType,
    LaneChangeActionType,
    Plan,
    SpeedActionType,
    Tracker,
    Waypoints,
)
from tshub.sim.vehicle.state import SUBSCRIPTION, VehicleState

logger = logging.getLogger(__name__)

# 前车 (VAR_LEADER) 需要额外的参数 dist, 只能用 subscribeLeader 单独订阅
_VARIABLES = [var for var in SUBSCRIPTION if var != tc.VAR_LEADER]

# SUMO 的 speedMode / laneChangeMode (https://sumo.dlr.de/docs/TraCI/Change_Vehicle_State.html)
SPEED_MODE_SUMO = 31  # SUMO 默认值: 遵守安全车距、最大加/减速度、路权和红灯
SPEED_MODE_FREE = 0  # 通过 traci 设定的速度不再被修正
# laneChangeMode 每两位一组 (从低位开始): 策略性 / 合作性 / 提速 / 靠右 / 执行 traci 请求时是否考虑周围车辆 / sublane
LANE_CHANGE_SUMO = 0b011001010101  # 1621, SUMO 默认值
LANE_CHANGE_BEHAVIOR = (
    0b010001010101  # 1109, 与默认值只差 bit 8-9 = 00: 执行 traci 的变道请求时不检查安全间隙
)
LANE_CHANGE_OFF = 0  # 完全关闭 SUMO 自己的变道 (轨迹跟踪时位置由 tshub 决定)

# 轨迹跟踪时 SUMO 中的位置与跟踪器相差超过这个距离 (m), 说明车辆被 SUMO 移动过 (例如碰撞), 跟踪器以 SUMO 为准
_RESYNC_DISTANCE = 0.5


class VehicleModule(DynamicModule):
    name = "vehicle"

    def __init__(self, sumo, clock, config, seed=None) -> None:
        super().__init__(sumo, clock, config, seed)
        if config.action_type not in BEHAVIORS:
            raise ValueError(f"车辆动作只支持 {list(BEHAVIORS)}, 现在是 {config.action_type}.")
        if config.tracker not in TRACKERS:
            raise ValueError(f"轨迹跟踪器只支持 {list(TRACKERS)}, 现在是 {config.tracker}.")
        self.behavior_type = BEHAVIORS[config.action_type]
        self.behaviors = {}  # 第一次收到行为级动作时创建
        self.plans: dict[str, Plan] = {}  # 正在跟踪的轨迹
        self.trackers: dict[str, Tracker] = {}  # 每辆车一个跟踪器, 保存模型的内部状态 (速度, 转角)
        self.expected: dict[str, tuple[float, float, float]] = {}  # 这一步 moveToXY 的目标位姿
        self.destinations: dict[str, str] = {}  # 开始轨迹跟踪时 route 的终点, 交还时重新规划到这里
        self.pending_reroute: set[str] = set()  # 交还时在路口内部, 等到了普通 edge 再重新规划
        self._extend_failed: dict[
            str, tuple[str, str]
        ] = {}  # 记录不可达的 (road_id, destination), 避免每步重复 findRoute
        # 路网不变, 静态信息只查询一次: 车道中心线 (点, 累计长度, 车道长度), 车道的后继 [(toLane, viaLane)], 变道用的车道信息
        self._lane_shapes: dict[str, tuple[list[tuple[float, float]], list[float], float]] = {}
        self._lane_links: dict[str, list[tuple[str, str]]] = {}
        self._behavior_cache: dict[Any, Any] = {}
        self._spawn()
        self.advance()  # reset 时的 obs

    @property
    def domain(self):
        return self.sumo.vehicle

    # ------------------------------------------------------------------
    # 车辆的加入, 进入和离开
    # ------------------------------------------------------------------
    def _spawn(self) -> None:
        """加入 VehicleConfig.spawn 中的车辆: 先用 route.add 定义路径, 再 vehicle.add"""
        for veh_id, spawn in (self.config.spawn or {}).items():
            route_id = f"tshub_route__{veh_id}"
            self.sumo.route.add(route_id, list(spawn.route))
            # 出发时间不晚于当前时间时立即出发 ('now'), 否则交给 SUMO 在 depart 时插入
            depart = "now" if spawn.depart <= self.clock.time_s else str(spawn.depart)
            self.sumo.vehicle.add(
                veh_id,
                route_id,
                typeID=spawn.vtype,
                depart=depart,
                departLane=str(spawn.depart_lane),
                departPos=str(spawn.depart_pos),
                departSpeed=str(spawn.depart_speed),
            )
            logger.info(f"SIM: Spawn vehicle {veh_id} on {list(spawn.route)} at {depart}.")

    @property
    def _controlled_types(self):
        return self.config.controlled_vtypes

    def _object_type(self, state: VehicleState) -> str:
        return state.vehicle_type

    def _new_state(self, veh_id: str) -> VehicleState:
        self.sumo.vehicle.subscribe(veh_id, _VARIABLES)
        # dist=0 表示只在车辆自己的「刹车距离」内查找前车 (SUMO 的默认行为), 超出范围时返回 None
        self.sumo.vehicle.subscribeLeader(veh_id, dist=0)
        state = VehicleState(id=veh_id)
        # 订阅在这一步就会返回结果, 所以新进入的车辆当前步就有完整的状态
        state.update(self.sumo.vehicle.getSubscriptionResults(veh_id))
        return state

    def _on_add(self, state: VehicleState) -> None:
        if state.controlled:
            # 受控车辆默认处于行为级控制的模式:
            #   speedMode = 0: traci 设定的速度不再被安全规则修正, 所以可能闯红灯或追尾 (碰撞场景依赖这个设置);
            #   laneChangeMode = 1109: 执行 traci 的变道请求时不检查安全间隙
            self.sumo.vehicle.setSpeedMode(state.id, SPEED_MODE_FREE)
            self.sumo.vehicle.setLaneChangeMode(state.id, LANE_CHANGE_BEHAVIOR)

    def _on_remove(self, veh_id: str) -> None:
        """车辆离开路网, 删除与它有关的所有记录"""
        for records in (
            self.behaviors,
            self.plans,
            self.trackers,
            self.expected,
            self.destinations,
            self._extend_failed,
        ):
            records.pop(veh_id, None)
        self.pending_reroute.discard(veh_id)

    def _sync(self) -> None:
        super()._sync()
        collided = set(self.sumo.simulation.getCollidingVehiclesIDList())
        for veh_id, state in self.objects.items():
            state.collided = veh_id in collided
            # 部分 libsumo 版本对复合订阅返回 TraCIResult 代理。直接查询可得到可录制的信号灯列表。
            if not isinstance(state.next_tls, (list, tuple)):
                state.next_tls = self.sumo.vehicle.getNextTLS(veh_id)

    # ------------------------------------------------------------------
    # 指令
    # ------------------------------------------------------------------
    def _validate_command(self, action):
        if isinstance(action, Waypoints):
            return
        if not isinstance(action, dict):
            raise TypeError("Expected a vehicle command dictionary, Release or Waypoints")
        if self.config.action_type == "lane":
            if action.keys() != {"lane_change"}:
                raise ValueError("Expected lane_change")
            LaneActionType(action["lane_change"])
        elif self.config.action_type == "speed":
            if "speed_action" not in action or action.keys() - {"speed_action", "acceleration_rate"}:
                raise ValueError("Expected speed_action and optional acceleration_rate")
            SpeedActionType(action["speed_action"])
            rate = float(action.get("acceleration_rate", 2))
            if not math.isfinite(rate) or rate < 0:
                raise ValueError("Invalid acceleration_rate")
        else:
            if action.keys() != {"lane_change", "target_speed"}:
                raise ValueError("Expected lane_change and target_speed")
            LaneChangeActionType(action["lane_change"])
            speed = float(action["target_speed"])
            if not math.isfinite(speed) or (speed < 0 and speed != -1):
                raise ValueError("Invalid target_speed")

    def _command(self, state: VehicleState, action: Any) -> None:
        if isinstance(action, Waypoints):
            self._start_plan(state, action)
        else:
            self._behave(state, action)

    def _behave(self, state: VehicleState, action: dict[str, Any]) -> None:
        """行为级动作 (变道 / 速度), 会结束正在跟踪的轨迹"""
        veh_id = state.id
        if veh_id in self.plans:  # 从轨迹跟踪切换回行为级控制, 恢复变道模式与路线
            self.plans.pop(veh_id)
            self.expected.pop(veh_id, None)
            self._extend_failed.pop(veh_id, None)
            self.sumo.vehicle.setLaneChangeMode(veh_id, LANE_CHANGE_BEHAVIOR)
            if veh_id in self.destinations:
                self.pending_reroute.add(veh_id)
                self._reroute(state)
        behavior = self.behaviors.get(veh_id)
        if behavior is None:
            behavior = self.behaviors[veh_id] = self.behavior_type(
                veh_id, self.sumo, self.clock, self._behavior_cache
            )
        # 动作是 dict, 例如 {'lane_change': 2}, 按关键字传给具体的行为
        behavior.execute(state, **action)
        state.control_mode = "behavior"

    def _pose(self, state: VehicleState) -> tuple[float, float, float]:
        """车头中心的位姿 (x, y, yaw), yaw 由 SUMO 角度转换为数学角度"""
        return state.position[0], state.position[1], sumo_angle_to_yaw(state.heading)

    def _start_plan(self, state: VehicleState, command: Waypoints) -> None:
        """开始 (或替换) 一条轨迹. 替换时保留跟踪器的内部状态 (速度, 转角), 运动是连续的"""
        veh_id = state.id
        pose = self._pose(state)
        tracker = self.trackers.get(veh_id)
        if tracker is None:
            tracker = self.trackers[veh_id] = TRACKERS[self.config.tracker](
                length=state.length, **self.config.tracker_params
            )
            tracker.reset(pose, state.speed)
        elif veh_id not in self.plans:  # 之前跟踪过, 中间被行为级动作控制过: 从当前状态重新开始
            tracker.reset(pose, state.speed)
        if veh_id not in self.plans:
            # 位置由 tshub 决定, 关闭 SUMO 自己的变道, 避免它在两步之间把车换到别的车道
            self.sumo.vehicle.setLaneChangeMode(veh_id, LANE_CHANGE_OFF)
            if state.route:
                self.destinations.setdefault(veh_id, state.route[-1])
        self.plans[veh_id] = Plan(command, self.clock.time_s, pose)
        state.control_mode = "waypoints"

    def _release(self, state: VehicleState) -> None:
        """交还给 SUMO: 恢复默认的速度 / 变道模式, 并重新规划到开始控制前的终点"""
        veh_id = state.id
        self.plans.pop(veh_id, None)
        self.trackers.pop(veh_id, None)
        self.expected.pop(veh_id, None)
        self.behaviors.pop(veh_id, None)
        self._extend_failed.pop(veh_id, None)
        self.sumo.vehicle.setSpeedMode(veh_id, SPEED_MODE_SUMO)
        self.sumo.vehicle.setLaneChangeMode(veh_id, LANE_CHANGE_SUMO)
        self.sumo.vehicle.setSpeed(veh_id, -1)  # -1: 取消 traci 设定的速度, 回到跟驰模型
        state.control_mode = "sumo"
        state.plan_progress = state.reference_path = None
        if veh_id in self.destinations:
            self.pending_reroute.add(veh_id)
            self._reroute(state)

    def _reroute(self, state: VehicleState) -> None:
        """从当前 edge 重新规划到 destinations 中的终点 (最短路)

        路口内部 (':' 开头) 不能 setRoute, 等车辆到达下一个普通 edge 时再规划.
        """
        veh_id = state.id
        if not state.road_id or state.road_id.startswith(":"):
            return
        destination = self.destinations.pop(veh_id)
        self.pending_reroute.discard(veh_id)
        if destination == state.road_id:
            return
        route = self.sumo.simulation.findRoute(state.road_id, destination, vType=state.vehicle_type).edges
        if route:
            self.sumo.vehicle.setRoute(veh_id, list(route))
        else:
            logger.warning(f"SIM: {veh_id} 从 {state.road_id} 无法到达 {destination}, 保持当前 route.")

    # ------------------------------------------------------------------
    # 轨迹跟踪: simulationStep 之前写入位姿, 之后检查
    # ------------------------------------------------------------------
    def before_step(self) -> None:
        """每一步都要执行: 跟踪器推进一个步长, 用 moveToXY 把新位姿写入 SUMO

        moveToXY 在接下来的 simulationStep 中生效:
          + keepRoute=2: 车辆可以移动到任何位置, SUMO 把它匹配到最近的车道 (背景车因此能看到它并跟驰),
            匹配到 route 之外但相连的 edge 时自动更新 route;
          + angle: 车辆的朝向, 需要转换为 SUMO 角度;
          + 速度不需要单独设置, SUMO 用两步之间的位移除以步长得到 (getSpeed 返回的就是这个值).
        """
        t, dt = self.clock.time_s, self.clock.step_s
        for veh_id, plan in self.plans.items():
            (x, y, yaw), _speed = self.trackers[veh_id].step(plan, t, dt)
            self.sumo.vehicle.moveToXY(veh_id, "", -1, x, y, angle=yaw_to_sumo_angle(yaw), keepRoute=2)
            self.expected[veh_id] = (x, y, yaw)

    def _after_step(self) -> None:
        """simulationStep 之后: 跟踪器与 SUMO 对齐, 处理 route"""
        for veh_id in list(self.plans):
            state = self.objects[veh_id]
            ex, ey, _ = self.expected.get(veh_id, (*state.position, 0.0))
            if math.hypot(state.position[0] - ex, state.position[1] - ey) > _RESYNC_DISTANCE:
                self.trackers[veh_id].sync(self._pose(state))
            self._extend_route(state)
        for veh_id in list(self.pending_reroute):  # 交还时在路口内部的车辆
            if veh_id in self.objects:
                self._reroute(self.objects[veh_id])

    def _extend_route(self, state: VehicleState) -> None:
        """轨迹跟踪时车辆到达 route 的最后一个 edge, 但原来的终点在别处 (例如在路口转向了别的方向),
        把 route 延长到原来的终点. 否则车辆走到这个 edge 的末尾就会被 SUMO 认为到达终点而移出路网.
        """
        destination = self.destinations.get(state.id)
        if (
            destination is None
            or not state.route
            or state.road_id.startswith(":")
            or state.road_id != state.route[-1]
            or state.road_id == destination
        ):
            return
        pair = (state.road_id, destination)
        if self._extend_failed.get(state.id) == pair:
            return
        route = self.sumo.simulation.findRoute(state.road_id, destination, vType=state.vehicle_type).edges
        if route:
            self._extend_failed.pop(state.id, None)
            self.sumo.vehicle.setRoute(state.id, list(route))
        else:
            self._extend_failed[state.id] = pair
            logger.warning(
                f"SIM: {state.id} 从 {state.road_id} 无法延长路线到 {destination}, 保持当前 route."
            )

    def _plan_progress(self, state: VehicleState) -> dict[str, Any]:
        """轨迹跟踪的进度
        status: 'tracking' 正在跟踪 / 'braking' 轨迹已经走完, 正在减速 / 'stopped' 已经停车;
        remaining: 还没有到达时刻的 waypoint 个数;
        time_left: 距离轨迹结束的时间 (s);
        tracking_error: 车头与 t 时刻参考点的距离 (m), 同时包含横向和纵向 (时间) 误差;
        lateral_error: 车头到轨迹折线的距离 (m), 只包含横向误差.
        """
        plan, t = self.plans[state.id], self.clock.time_s
        (rx, ry), _, _ = plan.reference(t)
        _, lateral, _ = project_to_polyline(plan.points, plan.cum_s, state.position)
        if t < plan.end_time - 1e-9:
            status = "tracking"
        else:
            status = "stopped" if state.speed < 0.01 else "braking"
        return {
            "status": status,
            "remaining": plan.remaining(t),
            "time_left": max(0.0, plan.end_time - t),
            "tracking_error": math.hypot(state.position[0] - rx, state.position[1] - ry),
            "lateral_error": lateral,
        }

    # ------------------------------------------------------------------
    # 参考路径: 车道中心线
    # ------------------------------------------------------------------
    def _lane_shape(self, lane_id: str) -> tuple[list[tuple[float, float]], list[float], float]:
        """车道中心线的点, 每个点的累计长度, 以及车道长度 (lane_position 的单位)"""
        if lane_id not in self._lane_shapes:
            shape = [tuple(p[:2]) for p in self.sumo.lane.getShape(lane_id)]
            self._lane_shapes[lane_id] = (shape, cumulative_length(shape), self.sumo.lane.getLength(lane_id))
        return self._lane_shapes[lane_id]

    def _next_lane(self, lane_id: str, next_edge: str | None) -> str | None:
        """沿 route 的下一条车道

        lane.getLinks 返回 [(toLane, hasPrio, isOpen, hasFoe, viaLane, state, direction, length), ...],
        其中 toLane 和 viaLane 不变, 只查询一次:
          + 路口内部的车道 (':' 开头) 只有一个后继, 直接取它;
          + 普通车道取通往 route 中下一个 edge 的连接, 先走路口内部的 viaLane (有转弯的形状);
            当前车道不通往下一个 edge 时 (需要先变道) 返回 None, 参考路径到车道末端为止.
        """
        if lane_id not in self._lane_links:
            self._lane_links[lane_id] = [(link[0], link[4]) for link in self.sumo.lane.getLinks(lane_id)]
        links = self._lane_links[lane_id]
        if lane_id.startswith(":"):
            if next_edge is not None:
                for to_lane, via in links:
                    if to_lane.rsplit("_", 1)[0] == next_edge:
                        return via or to_lane
            return (links[0][1] or links[0][0]) if links else None
        for to_lane, via in links:
            if next_edge is not None and to_lane.rsplit("_", 1)[0] == next_edge:
                return via or to_lane
        return None

    def _reference_path(self, state: VehicleState) -> list[tuple[float, float]]:
        """从车头沿当前车道和 route 向前 reference_path_length 米的车道中心线, 每 spacing 米一个点

        lane_position 按车道长度 (lane length) 计量, 而 shape 的几何长度可能不同 (netconvert 允许 length 与形状不一致,
        例如弯道或手动指定 length), 所以起点按 shape 长度 / 车道长度 换算到 shape 上.
        """
        if not state.lane_id:
            return []
        length, spacing = self.config.reference_path_length, self.config.reference_path_spacing
        route, index = list(state.route), state.route_index
        lane = state.lane_id
        shape, cum_s, lane_length = self._lane_shape(lane)
        start = state.lane_position * (cum_s[-1] / lane_length if lane_length > 0 else 1.0)
        pieces: list[tuple[float, float]] = []
        remaining = length
        while lane is not None and remaining > 0:
            shape, cum_s, _ = self._lane_shape(lane)
            start = max(0.0, min(start, cum_s[-1]))
            end = min(cum_s[-1], start + remaining)
            # 这条车道上 [start, end] 的部分: 起点, 中间的形状点, 终点
            pieces.append(point_at_distance(shape, cum_s, start)[0])
            pieces.extend(p for p, s in zip(shape, cum_s) if start < s < end)
            pieces.append(point_at_distance(shape, cum_s, end)[0])
            remaining -= end - start
            # 进入普通车道时 route_index + 1, 路口内部的车道不在 route 中
            next_edge = route[index + 1] if 0 <= index < len(route) - 1 else None
            lane = self._next_lane(lane, next_edge) if remaining > 0 else None
            if lane is not None and not lane.startswith(":"):
                index += 1
            start = 0.0
        # 按弧长重新采样为等间距的点
        cum_s = cumulative_length(pieces)
        count = int((cum_s[-1] + 1e-9) // spacing) + 1
        return [point_at_distance(pieces, cum_s, i * spacing)[0] for i in range(count)]

    # ------------------------------------------------------------------
    # BaseModule
    # ------------------------------------------------------------------
    def advance(self) -> None:
        """simulationStep 之后: 读取车辆的新状态, 跟踪器与 SUMO 对齐, 处理 route, 计算受控车辆的轨迹进度和参考路径"""
        self._sync()
        self._after_step()
        for veh_id, state in self.objects.items():
            if not state.controlled:
                continue
            state.plan_progress = self._plan_progress(state) if veh_id in self.plans else None
            if self.config.reference_path_length > 0:
                state.reference_path = self._reference_path(state)
