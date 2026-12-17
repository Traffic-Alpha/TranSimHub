"""按 SUMO 时钟插入已配置的事件，处理占位车辆并记录实际出发结果。"""

import json
import shutil
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree as ET

from tshub.scenario.events.config import configured_routes
from tshub.scenario.events.vehicle import STOP_TOLERANCE_M, parse_event_vehicle
from tshub.sim.clock import to_ms


@dataclass
class _Reservation:
    """同一时刻、事件和车道共用的纵向区间。位置从车道起点量起，单位为米。"""

    low: float
    high: float
    tail_speed: float

    def include(self, rear, end, speed):
        # 追尾车辆之间的空隙也要保留。后方车流能否刹住取决于最后一辆事件车的速度。
        if rear <= self.low:
            self.low, self.tail_speed = rear, speed
        self.high = max(self.high, end)

    def blocks(self, api, name, front, rear, step_s):
        """SUMO 先移动车流再插车，因此还要预留本步行程和减速到尾车速度的距离。"""
        gap = api.getMinGap(name)
        if rear > self.high + gap:
            return False
        speed = api.getSpeed(name)
        braking = max(0, speed**2 - self.tail_speed**2) / (2 * max(0.1, api.getDecel(name)))
        return front + gap + speed * step_s + braking >= self.low


def _remove(api, name, lane, position, event, time_s, reason):
    """先取消订阅，避免下一步仍收到已移除车辆的状态。"""
    api.unsubscribe(name)
    api.remove(name)
    return dict(id=name, lane=lane, position_m=round(position, 3), event=event, time_s=time_s, reason=reason)


class EventInsertion:
    """仅对本次运行独占的事件路线启用主动清场。独立导出的路线保留 SUMO 插入检查。

    调用顺序为 before_step → 仿真推进一步 → after_step。仅在到达出发时刻或
    事故车驶向停车点期间查询占用情况，不持续扫描整个路网。
    """

    @classmethod
    def for_scene(cls, scene, directory):
        route = Path(directory) / "events.rou.xml"
        configured_routes(scene.net_file, scene.events, route)
        return cls(route, route.with_name("event_insertions.json"))

    def record_to(self, directory, schedule):
        """将本回合的事件配置、实际路线和插入日志保存在录制目录。"""
        directory = Path(directory)
        (directory / "events.json").write_text(
            json.dumps({"events": schedule}, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        shutil.copyfile(self.route, directory / "events.rou.xml")
        self.log = directory / "event_insertions.json"
        self._write()

    def __init__(self, route, log):
        self.route = Path(route)
        self.log = Path(log)
        self.departures = defaultdict(list)
        self.reservations = defaultdict(dict)
        self.targets = {}
        self.approaching = {}
        self.records = []
        self.due = []
        self._prepare_route(route)
        self.events = {name for names in self.departures.values() for name in names}
        self.pending = sorted(self.departures, reverse=True)
        self._write()

    def _prepare_route(self, route):
        plan = ET.parse(route)
        types = {v.get("id"): v for v in plan.iterfind("vType")}
        for obj in plan.getroot():
            if obj.tag not in ("vehicle", "person"):
                continue
            name = obj.get("id")
            depart = to_ms(float(obj.get("depart")))
            self.departures[depart].append(name)
            if obj.tag == "person":
                continue

            kind = obj.get("type")
            model = types[kind]
            edge = obj.find("route").get("edges").split()[0]
            lane = edge + "_" + obj.get("departLane")
            pos = float(obj.get("departPos", "0"))
            stop = obj.find("stop")
            end = float(stop.get("endPos")) if stop is not None else pos
            item = parse_event_vehicle(name)
            # 临停和紧急车辆单独出发，不与其他道具共享预留区间。
            event = item.event if item else name.partition("_")[0]
            if kind.startswith(("crash_", "breakdown_")):
                self.targets[name] = (event, lane, end)
            rear = pos - float(model.get("length", "5"))
            speed = obj.get("departSpeed", "0")
            speed = float(model.get("maxSpeed", "0") if speed == "max" else speed)
            slots = self.reservations[depart]
            key = event, lane
            if key in slots:
                slots[key].include(rear, end, speed)
            else:
                slots[key] = _Reservation(rear, end, speed)
            obj.set("insertionChecks", "none")
        plan.write(route, encoding="utf-8", xml_declaration=True)

    def _occupants(self, sumo, at, clock):
        """先检查所有占位，再统一移除。不同事件重叠时直接报错，不能删掉另一组事件车。"""
        api = sumo.vehicle
        occupants = {}
        for (event, lane), slot in self.reservations[at].items():
            for name in sumo.lane.getLastStepVehicleIDs(lane):
                if name in occupants:
                    continue
                front = api.getLanePosition(name)
                rear = front - api.getLength(name)
                if name in self.events:
                    if front >= slot.low and rear <= slot.high:
                        raise ValueError(f"Events overlap on {lane} at {clock.time_s}: {name}, {event}")
                elif slot.blocks(api, name, front, rear, clock.step_s):
                    occupants[name] = (lane, front, event)
        return occupants

    def _clear_cut_ins(self, api, time_s):
        """插入后只处理驶入预留区间的直接前车。到达停车点立即停止清理。"""
        if not self.approaching:
            return
        active = set(api.getIDList())
        changed = False
        for name, record in list(self.approaching.items()):
            event, lane, end = self.targets[name]
            position = api.getLanePosition(name) if name in active else end
            if position >= end - STOP_TOLERANCE_M:
                del self.approaching[name]
                continue
            ahead = api.getLeader(name, end - position)
            if not ahead:
                continue
            blocker, gap = ahead
            if blocker not in active or blocker in self.events or position + gap > end:
                continue
            entry = _remove(api, blocker, lane, api.getLanePosition(blocker), event, time_s, "cut_in")
            record["removed"].append(entry)
            active.remove(blocker)
            changed = True
        if changed:
            self._write()

    def _write(self):
        self.log.write_text(json.dumps(self.records, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    def before_step(self, sumo, clock):
        """用整数毫秒匹配出发时刻，事件到期时才清理对应车道。"""
        self.due = []
        self._clear_cut_ins(sumo.vehicle, clock.time_s)
        while self.pending and self.pending[-1] <= clock.now_ms:
            at = self.pending.pop()
            occupants = self._occupants(sumo, at, clock)
            removed = [
                _remove(sumo.vehicle, name, lane, pos, event, clock.time_s, "insertion")
                for name, (lane, pos, event) in occupants.items()
            ]
            self.due.append(
                dict(
                    planned_s=at / 1000,
                    step_start_s=clock.time_s,
                    removed=removed,
                    scheduled=self.departures[at],
                )
            )

    def after_step(self, sumo):
        """核对实际出发列表。若未按时插入，先写日志再报错。"""
        if not self.due:
            return
        inserted = set(sumo.simulation.getDepartedIDList()) | set(sumo.simulation.getDepartedPersonIDList())
        for record in self.due:
            record["inserted"] = sorted(inserted.intersection(record["scheduled"]))
            record["missing"] = sorted(set(record["scheduled"]) - inserted)
            self.records.append(record)
            for name in record["inserted"]:
                if name in self.targets:
                    self.approaching[name] = record
        self._write()
        missing = [name for record in self.due for name in record["missing"]]
        self.due.clear()
        if missing:
            raise RuntimeError(f"Missed event insertions {missing}, see {self.log}")
