"""车辆和行人共用的动态对象管理逻辑。

两类对象都会进入和离开路网，每步按当前 ID 同步订阅。控制权由 ID、类型或
生成配置决定。Release 交还控制权，离开路网或已交还控制权的对象拒绝新动作。
"""

import logging
from abc import abstractmethod
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from typing import Any

from tshub.sim.base_module import BaseModule, state_dict

logger = logging.getLogger(__name__)


@dataclass
class Release:
    """结束对这个对象 (车辆 / 行人) 的控制, 交还给 SUMO (之后不再出现在 info['ready'] 中)"""


class DynamicModule(BaseModule):
    """管理成员随仿真步变化的对象集合。子类定义状态、订阅方式与动作。"""

    def __init__(self, sumo, clock, config, seed=None) -> None:
        super().__init__(sumo, clock, config, seed)
        self.objects: dict[str, Any] = {}  # id -> 状态 (dataclass)
        self.released: set[str] = set()  # Release 之后不再是受控对象
        self.highlighted: set[str] = set()  # 已经在 sumo-gui 中高亮的对象, 避免每一步重复调用
        self._spawned_controlled = {i for i, s in (config.spawn or {}).items() if s.controlled}
        self._controlled_ids: set[str] = set(config.controlled_ids)
        self._controlled_types_set: set[str] | None = None

    # -- 子类实现 --
    @property
    @abstractmethod
    def domain(self):
        """traci 中对应的域, 例如 self.sumo.vehicle"""

    @abstractmethod
    def _new_state(self, object_id: str):
        """新出现的对象: 订阅并返回状态 (这一步就要有完整的状态)"""

    @abstractmethod
    def _object_type(self, state) -> str:
        """对象的 vType, 用于判断是否受控"""

    @property
    @abstractmethod
    def _controlled_types(self) -> Iterable[str]:
        """类型在这里的对象是受控对象"""

    @abstractmethod
    def _command(self, state, action) -> None:
        """执行一条指令 (Release 以外)"""

    @abstractmethod
    def _release(self, state) -> None:
        """交还给 SUMO 时恢复 SUMO 的控制"""

    def _on_add(self, state) -> None:
        """新对象加入之后"""

    def _on_remove(self, object_id: str) -> None:
        """对象离开路网之后, 删除与它有关的记录"""

    # -- 同步 --
    def _is_controlled(self, object_id: str, object_type: str) -> bool:
        if object_id in self.released:
            return False
        if self._controlled_types_set is None:
            self._controlled_types_set = set(self._controlled_types)
        return (
            object_id in self._controlled_ids
            or object_type in self._controlled_types_set
            or object_id in self._spawned_controlled
        )

    def _sync(self) -> None:
        """与 SUMO 同步: 删除离开路网的对象, 更新已有对象, 加入新出现的对象"""
        ids = self.domain.getIDList()  # 顺序由 SUMO 决定, 每次运行相同
        present = set(ids)
        for object_id in [i for i in self.objects if i not in present]:
            # 离开路网时 SUMO 自动取消订阅
            del self.objects[object_id]
            self.highlighted.discard(object_id)
            self._on_remove(object_id)
        # 一次调用拿到所有已订阅对象的结果, 比逐个调用 getXXX 少很多次通信
        results = self.domain.getAllSubscriptionResults()
        objects = {}
        for object_id in ids:
            state = self.objects.get(object_id)
            if state is None:
                state = self._new_state(object_id)
                state.controlled = self._is_controlled(object_id, self._object_type(state))
                objects[object_id] = state
                self._on_add(state)
                if state.controlled:
                    logger.info(f"SIM: Controlled {self.name} {object_id} ({self._object_type(state)}).")
            else:
                state.update(results.get(object_id, {}))
                objects[object_id] = state
        self.objects = objects  # 按 getIDList 的顺序

    # -- 指令 --
    def prepare(self, actions):
        # 已离开的对象由 apply 统一记为 rejected，保持诊断信息与原始动作一致。
        for identity, action in actions.items():
            state = self.objects.get(identity)
            if state and state.controlled and action is not None and not isinstance(action, Release):
                self._validate_command(action)
        return actions

    @abstractmethod
    def _validate_command(self, action):
        """校验单个受控对象的指令，不改变仿真状态。"""

    def apply(self, actions: Mapping[str, Any]) -> None:
        for object_id, action in actions.items():
            if action is None:
                continue
            state = self.objects.get(object_id)
            if state is None or not state.controlled:
                # 不在路网中 (例如这一步刚刚到达终点) 或者不是受控对象 (例如已经 Release)
                self.reject(object_id)
                continue
            if isinstance(action, Release):
                self._release(state)
                self.released.add(object_id)
                state.controlled = False
                logger.info(f"SIM: Release {self.name} {object_id} to SUMO.")
                continue
            self._command(state, action)
            if self.config.highlight and object_id not in self.highlighted:
                self.domain.highlight(object_id, color=(255, 0, 0, 255))
                self.highlighted.add(object_id)

    # -- BaseModule --
    def observe(self) -> dict[str, dict[str, Any]]:
        return {object_id: state_dict(state) for object_id, state in self.objects.items()}

    def ready(self) -> list[str]:
        # 受控对象每一步都可以接受指令; 其余的由 SUMO 控制, 不出现在这里
        return [object_id for object_id, state in self.objects.items() if state.controlled]
