"""
@Author: WANG Maonan
@Date: 2023-08-25 17:09:18
@Description: Choose Next Phase (Synchronize), 多个路口同步决策的 choose_next_phase
多个路口一起控制时, 切换相位的路口要经过黄灯, 保持相位的路口没有黄灯, 两者下一次决策的时刻就不同了.
例如 yellow_time = 3, decision_interval = 5, Int-1 切换, Int-2 保持:
    choose_next_phase:      Int-1 |--5s--|-3s-|--5s--| 13 s 决策; Int-2 |--5s--|--5s--| 10 s 决策
    choose_next_phase_syn:  Int-1 |--5s--|-3s-|--5s--| 13 s 决策; Int-2 |--5s--|----8s----| 13 s 决策
保持相位时绿灯也多持续一个黄灯时间, 所有路口每 yellow_time + decision_interval 秒同时决策一次.
LastEditTime: 2026-11-06
"""

from tshub.sim.traffic_light.actions.phase_base import PhaseTLS


class ChooseNextPhaseSyn(PhaseTLS):
    def set_next_phases(self, new_phase: int) -> None:
        new_phase = int(new_phase)
        if new_phase == self.phase_index:
            self.keep_green()
        else:
            self.start_yellow(new_phase)
        self.schedule_next_action(self.yellow_time + self.decision_interval)
