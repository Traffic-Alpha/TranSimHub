"""所有仿真模块共用的步进接口。

Simulation 每步先准备整批动作，再执行 apply 和 before_step。仿真时钟推进后，
模块通过 advance 更新状态。依赖其他观测的模块（如 V2X）再调用 synchronize。
observe 只读取状态，ready 给出本步可以接收动作的对象 ID。
"""

from abc import ABC, abstractmethod
from copy import deepcopy
from dataclasses import fields
from typing import Any


def state_dict(state) -> dict[str, Any]:
    """Copy mutable fields, leaving scalar and immutable tuple values cheap."""

    return {
        f.name: deepcopy(value) if isinstance(value := getattr(state, f.name), (list, dict)) else value
        for f in fields(state)
    }


class BaseModule(ABC):
    """仿真模块的基类。只读模块只需实现 observe，可控模块还要实现 apply。"""

    name: str = ""  # obs / actions / info['ready'] 中使用的 key
    uses_obs: bool = False  # True 时 synchronize(obs) 会收到前面模块这一步的 obs

    def __init__(self, sumo, clock, config, seed: int | None = None) -> None:
        self.sumo = sumo  # traci connection (或 libsumo)
        self.clock = clock  # SimClock, 只读
        self.config = config
        self.seed = seed  # 这个模块的随机数种子
        self.rejected: list[str] = []  # 这一步 apply 中没有执行的动作, 每一步开始时由环境清空

    def reject(self, object_id: str) -> None:
        """这个对象这一步不能执行动作, 记入 info['rejected']"""
        self.rejected.append(object_id)

    @abstractmethod
    def observe(self) -> dict[str, dict[str, Any]]:
        """在每次 simulationStep 之后调用, 返回模块内所有对象的状态"""

    def synchronize(self, observations):
        """Update dependent state exactly once per tick, before read-only observation."""

    def prepare(self, actions):
        """校验动作并返回执行所需的数据。所有模块准备完毕后才会调用 apply。"""
        if not self.controllable:
            raise TypeError(f"Module {self.name} is read-only")

        return actions

    def apply(self, actions: dict[str, Any]) -> None:
        """在 simulationStep 之前调用, 执行动作"""
        raise TypeError(f"模块 '{self.name}' 只提供观测, 不接受动作.")

    def before_step(self) -> None:
        """simulationStep 之前调用 (在 apply 之后), 执行持续的指令"""

    def advance(self) -> None:
        """simulationStep 之后调用, 推进模块自己积分的对象"""

    def ready(self) -> list[str]:
        """这一步可以接受动作的对象"""
        return []

    @property
    def controllable(self) -> bool:
        return type(self).apply is not BaseModule.apply

    def close(self) -> None:
        """仿真关闭前调用, 释放模块持有的资源"""
