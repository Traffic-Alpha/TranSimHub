"""
@Author: WANG Maonan
@Date: 2023-08-25 16:55:36
@Description: 信号灯的动作类型, TrafficLightConfig.action_type 从 TLS_ACTIONS 中选择
+ next_or_not: action ∈ {0, 1}, 1 切换到下一个绿灯相位;
+ choose_next_phase: action = 绿灯相位序号;
+ choose_next_phase_syn: 同上, 但保持相位时也多持续一个黄灯时间, 多路口同步决策;
+ adjust_cycle_duration: action = 每个绿灯相位时长的调整量 (秒);
+ set_phase_duration: action = 当前绿灯相位的时长 (秒).
LastEditTime: 2026-11-06
"""

from tshub.sim.traffic_light.actions.adjust_cycle_duration import AdjustCycleDuration
from tshub.sim.traffic_light.actions.base import BaseTLS
from tshub.sim.traffic_light.actions.choose_next_phase import ChooseNextPhase
from tshub.sim.traffic_light.actions.choose_next_phase_syn import ChooseNextPhaseSyn
from tshub.sim.traffic_light.actions.duration_base import DurationTLS
from tshub.sim.traffic_light.actions.next_or_not import NextOrNot
from tshub.sim.traffic_light.actions.phase_base import PhaseTLS
from tshub.sim.traffic_light.actions.set_phase_duration import SetPhaseDuration

__all__ = [
    "AdjustCycleDuration",
    "BaseTLS",
    "ChooseNextPhase",
    "ChooseNextPhaseSyn",
    "DurationTLS",
    "NextOrNot",
    "PhaseTLS",
    "SetPhaseDuration",
    "TLS_ACTIONS",
]

TLS_ACTIONS = {
    "next_or_not": NextOrNot,
    "choose_next_phase": ChooseNextPhase,
    "choose_next_phase_syn": ChooseNextPhaseSyn,
    "adjust_cycle_duration": AdjustCycleDuration,
    "set_phase_duration": SetPhaseDuration,
}
