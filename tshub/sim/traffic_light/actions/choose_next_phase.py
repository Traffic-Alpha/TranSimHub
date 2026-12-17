"""
@Author: WANG Maonan
@Date: 2023-08-25 17:09:18
@Description: Choose Next Phase, 每次选择下一个绿灯相位, action = 绿灯相位的序号
+ 与当前相位相同: 保持, decision_interval 秒后再做下一次动作;
+ 与当前相位不同: 先经过 yellow_time 秒黄灯, 绿灯持续 decision_interval 秒后再做下一次动作.
LastEditTime: 2026-11-06
"""

from tshub.sim.traffic_light.actions.phase_base import PhaseTLS


class ChooseNextPhase(PhaseTLS):
    def set_next_phases(self, new_phase: int) -> None:
        new_phase = int(new_phase)
        if new_phase == self.phase_index:
            self.keep_green()
            self.schedule_next_action(self.decision_interval)
        else:
            self.start_yellow(new_phase)
            self.schedule_next_action(self.yellow_time + self.decision_interval)
