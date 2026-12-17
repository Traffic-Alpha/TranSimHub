"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 切换相位类动作 (next_or_not / choose_next_phase / choose_next_phase_syn) 的公共部分
+ build_phases: 把原方案改写为「只有绿灯 + 两两之间的黄灯」, 绿灯时长 3600 秒, SUMO 不会自己切换;
+ start_yellow(next_phase): 切换为 当前相位 -> next_phase 的黄灯, yellow_time 秒之后 update() 切换为绿灯;
+ keep_green(): 保持当前绿灯.
LastEditTime: 2026-11-25
"""

import logging

from tshub.sim.clock import to_ms
from tshub.sim.traffic_light.actions.base import BaseTLS, green_states

logger = logging.getLogger(__name__)

GREEN_HOLD = 3600  # 绿灯相位的时长 (秒), 足够长, 相当于让 SUMO 不自动切换


class PhaseTLS(BaseTLS):
    def __init__(self, tls_id: str, sumo, clock, config) -> None:
        super().__init__(tls_id, sumo, clock, config)
        # 决策间隔超过绿灯时长时, SUMO 会在两次决策之间自己切换相位
        if config.decision_interval is None or not 0 < config.decision_interval < GREEN_HOLD:
            raise ValueError(
                f"{config.action_type} 需要 0 < decision_interval < {GREEN_HOLD}, "
                f"现在是 {config.decision_interval}."
            )
        self.yellow_end_ms = None  # 黄灯结束的时间 (毫秒), None 表示当前不是黄灯
        self.yellow_dict = {}  # (i, j) -> 绿灯相位 i 切换到 j 时中间黄灯在方案中的下标

    def build_phases(self) -> None:
        """改写信号灯方案, 例如原方案 (绿灯 / 黄灯交替):
            0: G 'rrrrrrGGGGrrrrrGGGr', 1: y 'rrrrrryyyyrrrrryyyr', 2: G 'rrrrrrrrrrGrrrrrrrG', ...
        改写为: 先是所有绿灯相位 (0 ~ n-1, 时长 3600 秒), 后面是任意两个绿灯相位之间的黄灯 (时长 yellow_time):
            0 ~ 3: 绿灯; 4: (0 -> 1) 的黄灯, 5: (0 -> 2), 6: (0 -> 3), 7: (1 -> 0), ...
            yellow_dict = {(0, 1): 4, (0, 2): 5, (0, 3): 6, (1, 0): 7, ...}
        """
        Phase = self.sumo.trafficlight.Phase
        logic = self._current_logic()
        # 1. 只保留含有 'G' 且不含黄灯的绿灯相位
        greens = green_states(logic.phases)
        if not greens:
            raise ValueError(f"信号灯 {self.id} 的方案 {self.program_id} 没有绿灯相位.")
        phases = [Phase(GREEN_HOLD, state) for state in greens]
        # 2. i -> j 的黄灯: 逐个 link 比较, i 中是绿灯 ('G' 或让行绿灯 'g') 且 j 中是红灯 ('r' / 'R' / 's') 时,
        #    这个 link 由绿变红, 中间为 'y' (已经进入路口的让行左转车也需要黄灯清空);
        #    其他 link 保持 i 中的状态 (G -> G 继续绿灯, r -> G 在黄灯期间仍是红灯).
        #    黄灯时长设为 GREEN_HOLD, 由 update() 按 yellow_end_ms 精确切入目标绿灯, 防止 SUMO 自动滑入无关的 yellow_idx + 1
        if self.yellow_time > 0:
            for i, src in enumerate(greens):
                for j, dst in enumerate(greens):
                    if i == j:
                        continue
                    state = "".join("y" if a in "Gg" and b in "rRs" else a for a, b in zip(src, dst))
                    self.yellow_dict[(i, j)] = len(phases)
                    phases.append(Phase(GREEN_HOLD, state))
        self.num_green_phases = len(greens)
        # 3. 用新的相位替换原方案; type = 0 表示定时控制 (static), 不使用感应控制
        logic.type = 0
        logic.phases = phases
        self.sumo.trafficlight.setProgramLogic(self.id, logic)
        # setProgramLogic 不改变当前的相位编号和剩余时间: 原方案的编号在新方案中可能是另一个绿灯或者黄灯,
        # 到时间后 SUMO 会跳到新方案的 index + 1. 所以从新方案的第 0 个绿灯开始, 与 phase_index = 0 一致
        self.sumo.trafficlight.setPhase(self.id, 0)

    def start_yellow(self, next_phase: int) -> None:
        """从当前绿灯切换为黄灯, yellow_time 秒之后由 update() 切换为 next_phase 的绿灯

        时间线 (例如 yellow_time = 3, decision_interval = 5):
            t     : 做出切换的决策, 设置 i -> j 的黄灯
            t + 3 : update() 切换为 j 的绿灯
            t + 8 : 可以做下一次决策 (动作类型调用 schedule_next_action(yellow_time + decision_interval))
        """
        if not 0 <= next_phase < self.num_green_phases:
            raise ValueError(
                f"信号灯 {self.id} 的相位需要在 [0, {self.num_green_phases}) 中, 现在是 {next_phase}."
            )
        if next_phase == self.phase_index:  # 只有一个绿灯相位时 next_or_not 的「下一个」就是自己, 没有黄灯
            self.keep_green()
            return
        if self.yellow_time == 0:  # 无黄灯时直接切换到目标绿灯相位
            self.sumo.trafficlight.setPhase(self.id, next_phase)
            self.phase_index = next_phase
            self.yellow_end_ms = None
            return
        self.sumo.trafficlight.setPhase(self.id, self.yellow_dict[(self.phase_index, next_phase)])
        logger.debug(f"SIM: Time: {self.clock.time_s}; {self.id} yellow: {self.phase_index} -> {next_phase}.")
        self.phase_index = next_phase
        self.yellow_end_ms = self.clock.now_ms + to_ms(self.yellow_time)

    def keep_green(self) -> None:
        """保持当前绿灯相位 (setPhase 会重新计时, 绿灯不会自动结束)"""
        self.sumo.trafficlight.setPhase(self.id, self.phase_index)

    def update(self) -> bool:
        """黄灯时间到了切换为绿灯"""
        if self.yellow_end_ms is not None and self.clock.now_ms >= self.yellow_end_ms:
            self.sumo.trafficlight.setPhase(self.id, self.phase_index)
            self.yellow_end_ms = None
            return True
        return False
