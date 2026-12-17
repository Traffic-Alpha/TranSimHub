"""
@Author: WANG Maonan
@Date: 2024-06-27 17:49:38
@Description: Set Phase Duration, 每次设置当前绿灯相位的持续时间
+ action = 新的绿灯时长 (秒), 不小于 min_green; 修改会写入信号灯方案, 之后的周期也按新时长运行;
+ decision_interval 为 None 时每个相位开始时决策一次,
  否则跳过若干相位, 在至少 decision_interval 秒之后的相位开始时决策.
LastEditTime: 2026-11-25
"""

import logging
import math

from tshub.sim.traffic_light.actions.duration_base import DurationTLS

logger = logging.getLogger(__name__)


class SetPhaseDuration(DurationTLS):
    def __init__(self, tls_id: str, sumo, clock, config) -> None:
        super().__init__(tls_id, sumo, clock, config)
        self.decision_phase = 0  # 下一次动作设置时长的绿灯相位 (obs 中的当前相位见 current_phase)

    def set_next_phases(self, new_phase_duration: float) -> None:
        new_phase_duration = self.clip_green([float(new_phase_duration)])[0]

        # 1. 修改当前相位的绿灯时长, 写入方案 (之后的周期也使用) 并立即定位生效
        green = self.green_durations()
        old_duration = green[self.decision_phase]
        green[self.decision_phase] = new_phase_duration
        self.set_duration(green)
        self.sumo.trafficlight.setPhase(self.id, self.green_phase_indices[self.decision_phase])
        self.sumo.trafficlight.setPhaseDuration(self.id, new_phase_duration)
        logger.debug(
            f"SIM: Time: {self.clock.time_s}; {self.id} phase {self.decision_phase}: "
            f"{old_duration} -> {new_phase_duration}."
        )

        # 2. 计算下一次决策的时间与对应的绿灯相位
        if self.decision_interval is None:  # 下一个相位开始时决策
            delta = new_phase_duration + self.yellow_after[self.decision_phase]
            self.decision_phase = (self.decision_phase + 1) % self.num_green_phases
        else:
            cycle = sum(green) + self.green_loss
            if cycle <= 0:
                raise ValueError(f"{self.id}: 周期长度需要大于 0, 现在是 {cycle}.")
            delta = math.floor(self.decision_interval / cycle) * cycle
            while True:
                delta += green[self.decision_phase] + self.yellow_after[self.decision_phase]
                self.decision_phase = (self.decision_phase + 1) % self.num_green_phases
                if delta >= self.decision_interval - 1e-9:
                    break
        self.next_action_time = self.clock.time_s + delta
