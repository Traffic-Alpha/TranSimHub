"""
@Author: WANG Maonan
@Date: 2023-08-25 17:09:32
@Description: Next or Not, 每次决定是否切换到下一个绿灯相位, action ∈ {0, 1}
+ 1: 切换到下一个相位 (0 -> 1 -> ... -> n-1 -> 0), 先经过 yellow_time 秒黄灯, 绿灯持续 decision_interval 秒后再做下一次动作;
+ 0: 保持当前相位, decision_interval 秒后再做下一次动作 (只有一个绿灯相位时 1 也是保持).
LastEditTime: 2026-11-25
"""

from tshub.sim.traffic_light.actions.phase_base import PhaseTLS


class NextOrNot(PhaseTLS):
    def set_next_phases(self, switch: int) -> None:
        if switch not in (0, 1):
            raise ValueError(f"next_or_not 的动作只可以是 0 或 1, 现在是 {switch}.")
        if switch and self.num_green_phases > 1:
            self.start_yellow((self.phase_index + 1) % self.num_green_phases)
            self.schedule_next_action(self.yellow_time + self.decision_interval)
        else:
            self.keep_green()
            self.schedule_next_action(self.decision_interval)
