"""
@Author: WANG Maonan
@Date: 2026-11-05
@Description: 调整相位时长类动作 (adjust_cycle_duration / set_phase_duration) 的公共部分
+ 黄灯包含在信号灯方案中, 由 SUMO 自己按方案切换, 不使用 PhaseTLS.start_yellow;
+ build_phases: 绿灯设为 init_green, 黄灯设为 yellow_time, 去掉全红相位;
+ set_duration: 修改所有绿灯相位的时长;
+ clip_green: 保证绿灯不小于 min_green;
+ current_phase: 由 SUMO 当前的相位编号得到绿灯相位编号 (黄灯期间为下一个绿灯相位, 与切换相位类相同).
周期长度沿用 Webster 配时中的写法: C = sum(g_i) + L, 其中 g_i 是各绿灯相位时长,
L 是一个周期内的损失时间 (这里只算黄灯, 即 green_loss = 所有相位时长之和 - 绿灯时长之和).
LastEditTime: 2026-11-25
"""

import logging
import math

from tshub.sim.traffic_light.actions.base import BaseTLS, is_green_phase

logger = logging.getLogger(__name__)


class DurationTLS(BaseTLS):
    def __init__(self, tls_id: str, sumo, clock, config) -> None:
        super().__init__(tls_id, sumo, clock, config)
        if not math.isfinite(config.min_green) or config.min_green <= 0:
            raise ValueError(f"TrafficLightConfig.min_green 需要是正有限数, 现在是 {config.min_green}.")
        if not math.isfinite(config.init_green) or config.init_green <= 0:
            raise ValueError(f"TrafficLightConfig.init_green 需要是正有限数, 现在是 {config.init_green}.")
        self.min_green = config.min_green  # 最小绿灯时间 (秒)
        self.init_green = config.init_green  # 初始绿灯时间 (秒)
        self.green_loss = 0.0  # 一个周期内所有黄灯时间之和, build_phases 时计算
        self.yellow_after: list[float] = []  # 每个绿灯相位 i 之后到下一个绿灯相位之间的黄灯总时长
        self.green_of_phase: list[
            int
        ] = []  # SUMO 方案中第 k 个相位 -> 绿灯相位编号 (黄灯取下一个绿灯), build_phases 时计算
        self.green_phase_indices: list[int] = []  # 第 i 个绿灯相位在 SUMO 方案中的下标
        self._is_green: list[bool] = []  # SUMO 方案中第 k 个相位是否为绿灯相位
        self._logic = None  # 缓存当前方案, 避免每步重复 getAllProgramLogics

    def green_durations(self) -> list[float]:
        """当前方案中所有绿灯相位的时长, 例如 [20, 20, 20, 20]"""
        logic = self._logic if self._logic is not None else self._current_logic()
        return [p.duration for p in logic.phases if is_green_phase(p.state)]

    @staticmethod
    def _set_phase_time(phase, duration: float) -> None:
        # duration = minDur = maxDur: 固定时长, 即使方案被当作感应控制也不会伸缩
        phase.duration = phase.minDur = phase.maxDur = duration

    def build_phases(self) -> None:
        logic = self._current_logic()
        new_phases = []
        for phase in logic.phases:
            if is_green_phase(phase.state):
                self._set_phase_time(phase, self.init_green)
                new_phases.append(phase)
            elif "y" in phase.state or "Y" in phase.state:
                if self.yellow_time > 0:
                    self._set_phase_time(phase, self.yellow_time)
                    new_phases.append(phase)
            # 全红等其他相位不保留
        first_green = next((i for i, p in enumerate(new_phases) if is_green_phase(p.state)), None)
        if first_green is None:
            raise ValueError(f"信号灯 {self.id} 的方案 {self.program_id} 没有绿灯相位.")
        if first_green > 0:
            new_phases = new_phases[first_green:] + new_phases[:first_green]
        logic.type = 0
        logic.phases = tuple(new_phases)
        self.sumo.trafficlight.setProgramLogic(self.id, logic)
        # 确保从第 0 个相位 (首个绿灯相位) 开始, 并设置当前相位的时长
        self.sumo.trafficlight.setPhase(self.id, 0)
        self.sumo.trafficlight.setPhaseDuration(self.id, self.init_green)
        self._logic = logic

        self._is_green = [is_green_phase(p.state) for p in new_phases]
        self.green_phase_indices = [i for i, g in enumerate(self._is_green) if g]
        self.num_green_phases = len(self.green_phase_indices)
        # 计算每个绿灯相位 i 之后到下一个绿灯相位之间的实际非绿灯 (黄灯) 总时长
        n_phases = len(new_phases)
        self.yellow_after = []
        for idx_pos, start in enumerate(self.green_phase_indices):
            nxt = self.green_phase_indices[(idx_pos + 1) % self.num_green_phases]
            k = (start + 1) % n_phases
            y_sum = 0.0
            while k != nxt:
                y_sum += new_phases[k].duration
                k = (k + 1) % n_phases
            self.yellow_after.append(y_sum)
        # L = 所有黄灯时间之和, 之后计算周期 C = sum(g) + L
        self.green_loss = sum(self.yellow_after)
        # 第 k 个相位对应的绿灯编号: 绿灯为自己的编号, 黄灯为之后的第一个绿灯 (循环)
        numbers, count = [], 0
        for g in self._is_green:
            numbers.append(count if g else None)
            count += int(g)
        self.green_of_phase = [
            next(
                numbers[(k + d) % n_phases]
                for d in range(n_phases)
                if numbers[(k + d) % n_phases] is not None
            )
            for k in range(n_phases)
        ]

    def current_phase(self, sumo_phase: int | None = None) -> int:
        k = self.sumo.trafficlight.getPhase(self.id) if sumo_phase is None else sumo_phase
        return self.green_of_phase[k] if 0 <= k < len(self.green_of_phase) else 0

    def clip_green(self, durations: list[float]) -> list[float]:
        """把小于 min_green 的绿灯时长截断到 min_green"""
        values = [float(d) for d in durations]
        if any(not math.isfinite(d) for d in values):
            raise ValueError(f"{self.id}: 绿灯时长需要是有限数, 现在是 {durations}.")
        clipped = [max(d, self.min_green) for d in values]
        if clipped != values:
            logger.warning(f"SIM: {self.id} green {values} < min_green {self.min_green}, clip to {clipped}.")
        return clipped

    def set_duration(self, durations: list[float]) -> None:
        """设置所有绿灯相位的时长, 例如 [20, 10, 20, 10]"""
        logic = self._logic if self._logic is not None else self._current_logic()
        green_phases = [phase for phase in logic.phases if is_green_phase(phase.state)]
        if len(green_phases) != len(durations):
            raise ValueError(f"{self.id}: 需要 {len(green_phases)} 个绿灯时长, 现在是 {len(durations)} 个.")
        for phase, duration in zip(green_phases, durations):
            self._set_phase_time(phase, duration)
        self.sumo.trafficlight.setProgramLogic(self.id, logic)
        self._logic = logic
