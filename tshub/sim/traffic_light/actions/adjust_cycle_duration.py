"""
@Author: WANG Maonan
@Date: 2024-05-01 14:57:18
@Description: Adjust Cycle Duration, 每次对一个周期内所有绿灯相位的时长进行微调
+ action = [Δt_0, Δt_1, ...] (秒), 例如时长 [30, 30, 30, 30] + 动作 [5, 0, -5, 5] -> [35, 30, 25, 35];
+ decision_interval 为 None 时每个周期调整一次, 否则每隔 ceil(decision_interval / cycle) 个周期调整一次.
LastEditTime: 2026-11-25
"""

import logging
import math

from tshub.sim.traffic_light.actions.duration_base import DurationTLS

logger = logging.getLogger(__name__)


class AdjustCycleDuration(DurationTLS):
    def set_next_phases(self, adjust_phase: list[float]) -> None:
        green = self.green_durations()
        if len(adjust_phase) != len(green):
            raise ValueError(f"{self.id}: 需要 {len(green)} 个调整量, 现在是 {len(adjust_phase)} 个.")
        # g_i' = max(g_i + Δt_i, min_green)
        new_green = self.clip_green([g + float(d) for g, d in zip(green, adjust_phase)])
        # 新的周期 C = sum(g_i') + L (L 为黄灯损失时间)
        cycle = sum(new_green) + self.green_loss
        if cycle <= 0:
            raise ValueError(f"{self.id}: 周期长度需要大于 0, 现在是 {cycle}.")

        self.set_duration(new_green)
        # 每次决策都在周期起点: 定位到第 0 相位并立即应用新的第 0 相位时长
        self.sumo.trafficlight.setPhase(self.id, 0)
        self.sumo.trafficlight.setPhaseDuration(self.id, new_green[0])

        # 距离下一次动作的时间: decision_interval 向上取整到整数个周期, 保证仍在周期起点决策
        delta = cycle if self.decision_interval is None else math.ceil(self.decision_interval / cycle) * cycle
        self.next_action_time = self.clock.time_s + delta
        logger.debug(
            f"SIM: Time: {self.clock.time_s}; {self.id} durations {green} -> {new_green}; "
            f"cycle {cycle}; next action at {self.next_action_time}."
        )
