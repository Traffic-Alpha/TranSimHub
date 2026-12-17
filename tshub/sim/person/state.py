"""
@Author: WANG Maonan
@Date: 2023-11-24 15:48:01
@Description: 一个行人的状态
- https://sumo.dlr.de/docs/TraCI/Person_Value_Retrieval.html
LastEditTime: 2026-11-24
"""

from dataclasses import dataclass

import traci.constants as tc

SUBSCRIPTION = {
    tc.VAR_TYPE: "person_type",
    tc.VAR_ANGLE: "heading",
    tc.VAR_POSITION: "position",
    tc.VAR_POSITION3D: "position_3d",
    tc.VAR_SPEED: "speed",
    tc.VAR_ROAD_ID: "road_id",
    tc.VAR_LANEPOSITION: "lane_position",
    tc.VAR_WAITING_TIME: "waiting_time",
    tc.VAR_NEXT_EDGE: "next_edge",
}


TYPE_SUFFIX = "@ignore_red_"  # 闯红灯时行人换成的 vType: '<原 vType>@ignore_red_<秒>' (见 module.py)


@dataclass
class PersonState:
    id: str
    person_type: str = ""  # SUMO 行人类型 (vType id)
    heading: float = 0.0  # SUMO 角度 (°), 正北为 0, 顺时针
    position: tuple[float, float] = (0.0, 0.0)
    position_3d: tuple[float, float, float] = (0.0, 0.0, 0.0)
    speed: float = 0.0  # m/s
    road_id: str = ""
    lane_position: float = 0.0  # 在 edge 上的位置 (m)
    waiting_time: float = 0.0  # s
    next_edge: str = ""  # 步行时路径上的下一个 edge, 没有时为空字符串
    controlled: bool = False  # 受控行人 (见 PersonConfig)
    ignore_red: float = 0.0  # 闯红灯: 人行横道红灯亮起不到这么多秒时仍然过街, 0 为遵守信号
    speed_override: float | None = None  # 指令设定的步行速度 (m/s), None 为 vType 的速度
    # 闯红灯事件 (sumo_tools.demand.events 的 jaywalk): '' 不是 / 'approaching' 还没走上人行横道 /
    # 'red' / 'yellow' / 'green' 走上人行横道时的灯色 (只有 'red' 是真正闯了红灯)
    jaywalk: str = ""

    def update(self, values) -> None:
        for var, value in values.items():
            name = SUBSCRIPTION.get(var)
            if name == "person_type":  # 闯红灯的 vType 报告为原来的 vType
                value = value.split(TYPE_SUFFIX)[0]
            if name is not None:
                setattr(self, name, value)
