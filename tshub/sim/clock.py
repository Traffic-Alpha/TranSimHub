"""
@Author: WANG Maonan
@Date: 2026-10-31
@Description: 仿真时钟, 整个 tshub 唯一的时间来源
+ 时间用整数毫秒保存, 与 SUMO 内部一致, 比较时不会有浮点误差;
+ 环境在 reset 和每次 simulationStep 之后调用 tick, 各个模块只读取它;
+ 对外都用秒: time_s 当前时间, step_s 步长.
为什么用整数毫秒: 浮点数累加有误差, 例如步长 0.1 s 时 0.1 * 3 = 0.30000000000000004,
用 time >= next_action_time 判断决策时刻会错过或者提前一步; 毫秒整数比较没有这个问题.
LastEditTime: 2026-11-05
"""

from dataclasses import dataclass


def to_ms(seconds: float) -> int:
    """秒 -> 整数毫秒"""
    return round(seconds * 1000)


@dataclass
class SimClock:
    step_ms: int = 1000  # 仿真步长 (毫秒)
    now_ms: int = 0  # 当前仿真时间 (毫秒)
    steps: int = 0  # reset 之后走过的步数
    last_dt_ms: int = 0  # 上一次 tick 推进的时间 (毫秒), 用于兼容单次多步跳跃

    @property
    def time_s(self) -> float:
        """当前仿真时间 (秒)"""
        return self.now_ms / 1000

    @property
    def step_s(self) -> float:
        """仿真步长 (秒)"""
        return self.step_ms / 1000

    def reset(self, sumo) -> None:
        """仿真开始时从 SUMO 读取步长和开始时间"""
        self.step_ms = to_ms(sumo.simulation.getDeltaT())
        self.now_ms = to_ms(sumo.simulation.getTime())
        self.steps = 0
        self.last_dt_ms = self.step_ms

    def tick(self, sumo) -> None:
        """每次 simulationStep 之后更新
        时间直接从 SUMO 读取, 而不是 now_ms += step_ms, 这样即使 SUMO 一次走了多步 (例如 simulationStep(t)) 也不会错位
        """
        new_ms = to_ms(sumo.simulation.getTime())
        self.last_dt_ms = max(0, new_ms - self.now_ms)
        self.now_ms = new_ms
        self.steps += 1

    def every(self, interval_s: float, start_s: float = 0) -> bool:
        """从 start_s 开始, 每隔 interval_s 秒返回一次 True, 例如每 1 s 保存一次图像.
        间隔不是步长的整数倍时, 在每个整倍数之后的第一步返回 True.
        """
        interval_ms = to_ms(interval_s)
        if interval_ms <= 0:
            raise ValueError(f"interval_s 需要大于 0, 现在是 {interval_s}.")
        # offset 是从 start_s 开始经过的时间; offset % interval 是距离上一个整倍数时刻经过的时间,
        # 它小于本步推进的时间, 说明上一个整倍数时刻落在 (上一步, 这一步] 之间, 也就是「刚刚经过」
        #   例如 interval = 1.0 s, step = 0.3 s: 时间 0.0, 1.2, 2.1, 3.0 ... 返回 True
        offset = self.now_ms - to_ms(start_s)
        return offset >= 0 and offset % interval_ms < max(self.step_ms, self.last_dt_ms)
