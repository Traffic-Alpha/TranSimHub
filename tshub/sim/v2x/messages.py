"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: v2x 的消息
+ Message: 发送的消息, payload 可以是任意内容 (状态 dict, 图像, 特征, 语言指令 ...), 信道只关心它的大小;
+ Periodic: 周期消息, 例如路口每 0.1 s 广播 SPaT, 车辆每 0.1 s 广播自己的状态;
+ 常用的消息内容: spat (信号灯相位与时间, 参考 SAE J2735 SPaT), bsm (车辆基本安全消息, 参考 SAE J2735 BSM / ETSI CAM);
+ 大小估计: payload_size_bits / image_size_bits.
dst 的写法: 一个 id / id 的列表 (单播, 自适应速率) / 'broadcast' 或者节点类型 'vehicle' / 'rsu' / 'aircraft'
(广播给范围内这一类的所有节点, 固定速率).
LastEditTime: 2026-11-06
"""

import dataclasses
import json
import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

BROADCAST_TARGETS = ("broadcast", "vehicle", "rsu", "aircraft")


@dataclass
class Message:
    src: str  # 发送节点的 id
    dst: str | Sequence[str]  # 接收节点 (见文件开头)
    payload: Any = None
    size_bits: int | None = None  # 消息大小 (bit); None 时由 payload_size_bits 估计
    topic: str = ""  # 消息类型, 例如 'spat' / 'bsm' / 'intent' / 'image', 接收方用来区分

    def __post_init__(self) -> None:
        if self.size_bits is not None and (not math.isfinite(self.size_bits) or self.size_bits < 0):
            raise ValueError(f"Message.size_bits 不能为负数, 现在是 {self.size_bits}.")


@dataclass
class Context:
    """周期消息生成 payload 时可以使用的信息"""

    obs: dict[str, Any]  # 上一步的 obs
    sumo: Any  # traci connection
    time: float  # 当前仿真时间 (s)


@dataclass
class Periodic:
    """周期消息: 每 interval 秒, src 中的每个节点调用 payload(node_id, context) 生成内容并发送

    Args:
        src: 节点类型 ('vehicle' / 'rsu' / 'aircraft') 或者节点 id 的列表.
        payload: (node_id, Context) -> 内容; 返回 None 时这一次不发送.
        dst: 同 Message.dst, 默认广播.
    """

    src: str | Sequence[str]
    payload: Callable[[str, Context], Any]
    interval: float = 0.1
    dst: str | Sequence[str] = "broadcast"
    size_bits: int | None = None
    topic: str = ""

    def __post_init__(self) -> None:
        if not math.isfinite(self.interval) or self.interval <= 0:
            raise ValueError(f"Periodic.interval 需要大于 0, 现在是 {self.interval}.")
        if isinstance(self.src, str):
            if self.src not in ("vehicle", "rsu", "aircraft"):
                raise ValueError(
                    f"Periodic.src 为字符串时只能是 ('vehicle', 'rsu', 'aircraft'), 现在是 {self.src!r}."
                )
        elif isinstance(self.src, (bytes, bytearray)) or not isinstance(self.src, Sequence):
            raise TypeError(f"Periodic.src 需要是节点类型或节点 id 序列, 现在是 {type(self.src).__name__}.")
        if self.size_bits is not None and (not math.isfinite(self.size_bits) or self.size_bits < 0):
            raise ValueError(f"Periodic.size_bits 不能为负数, 现在是 {self.size_bits}.")


# ----------------------------------------------------------------------
# 大小估计
# ----------------------------------------------------------------------
def _strip_binary(value: Any) -> tuple[Any, int]:
    """分离嵌套结构中的 ndarray / bytes, 直接按原始字节数累加, 避免 json.dumps 展开数组"""
    if isinstance(value, np.ndarray):
        return None, value.nbytes
    if isinstance(value, (bytes, bytearray)):
        return None, len(value)
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        value = {f.name: getattr(value, f.name) for f in dataclasses.fields(value)}
    if isinstance(value, dict):
        cleaned = {}
        total = 0
        for k, v in value.items():
            cv, nb = _strip_binary(v)
            cleaned[k] = cv
            total += nb
        return cleaned, total
    if isinstance(value, (list, tuple)):
        cleaned_list = []
        total = 0
        for item in value:
            ci, nb = _strip_binary(item)
            cleaned_list.append(ci)
            total += nb
        return cleaned_list, total
    return value, 0


def payload_size_bits(payload: Any) -> int:
    """估计 payload 的大小 (bit): bytes / numpy 数组按实际字节数, 其余按 JSON 序列化后的长度 (近似消息编码后的大小)"""
    if payload is None:
        return 0
    if isinstance(payload, (bytes, bytearray)):
        return 8 * len(payload)
    if isinstance(payload, np.ndarray):
        return 8 * payload.nbytes
    if isinstance(payload, str):
        return 8 * len(payload.encode("utf-8"))
    cleaned, binary_bytes = _strip_binary(payload)
    json_bytes = len(json.dumps(cleaned, default=_json_default, separators=(",", ":")).encode("utf-8"))
    return 8 * (binary_bytes + json_bytes)


def _json_default(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer, np.bool_)):
        return value.item()
    return str(value)


def image_size_bits(
    height: int, width: int, channels: int = 3, bits_per_channel: int = 8, compression: float = 1.0
) -> int:
    """图像大小 = H * W * C * bit / 压缩比. 例如 1280x720 RGB 不压缩约 22 Mbit (2.7 MB), JPEG 一般可以压缩 10 ~ 20 倍"""
    for name, val in (
        ("height", height),
        ("width", width),
        ("channels", channels),
        ("bits_per_channel", bits_per_channel),
    ):
        if isinstance(val, bool) or not isinstance(val, int) or val < 0:
            raise ValueError(f"image_size_bits 的 {name} 需要是非负整数, 现在是 {val!r}.")
    if compression <= 0 or not math.isfinite(compression):
        raise ValueError(f"image_size_bits 的 compression 需要是有限正数, 现在是 {compression!r}.")
    return int(math.ceil(height * width * channels * bits_per_channel / compression))


# ----------------------------------------------------------------------
# 常用的消息内容
# ----------------------------------------------------------------------
def spat(sumo, tls_id: str, time: float, horizon: float = 120.0) -> dict[str, Any]:
    """信号灯相位与时间 (Signal Phase and Timing, 参考 SAE J2735 SPaT 的 likelyTime)

    按 SUMO 当前的配时方案向后推算 horizon 秒内每个 link 的绿灯时间窗:
        当前相位还剩 nextSwitch - time 秒, 之后的相位按方案中的 duration 依次排列.
    对固定配时是准确的; 信号灯由 tshub 的 TLS 模块 (强化学习等) 控制时, 只有当前相位的结束时间是确定的,
    之后的时间窗是「按原方案的估计」.

    Returns:
        {'tls_id', 'time', 'state': 当前每个 link 的灯色 (r/y/g/G),
         'time_to_switch': 当前相位的剩余时间 (s),
         'green_windows': {link_index: [(start, end), ...]} 相对于 time 的绿灯时间窗 (s)}
    """
    tls = sumo.trafficlight
    program = tls.getProgram(tls_id)
    logic = next(
        (logic_item for logic_item in tls.getAllProgramLogics(tls_id) if logic_item.programID == program),
        None,
    )
    state = tls.getRedYellowGreenState(tls_id)
    remaining = max(0.0, tls.getNextSwitch(tls_id) - time)
    windows: dict[int, list[list[float]]] = {i: [] for i in range(len(state))}
    if logic is not None and logic.phases and any(p.duration > 0 for p in logic.phases):
        phases, k, start, duration = logic.phases, tls.getPhase(tls_id), 0.0, remaining
        while start < horizon:
            phase_state = phases[k].state if 0 <= k < len(phases) else state
            end = min(horizon, start + max(0.0, duration))
            if end > start:
                for i, c in enumerate(phase_state[: len(state)]):
                    if c in "gG":  # 绿灯: 与上一个时间窗相连时合并
                        if windows[i] and abs(windows[i][-1][1] - start) < 1e-6:
                            windows[i][-1][1] = end
                        else:
                            windows[i].append([start, end])
            start, k = end, (k + 1) % len(phases)
            duration = phases[k].duration
    return {
        "tls_id": tls_id,
        "time": time,
        "state": state,
        "time_to_switch": remaining,
        "green_windows": {i: [tuple(w) for w in ws] for i, ws in windows.items()},
    }


def bsm(vehicle: dict[str, Any], time: float) -> dict[str, Any]:
    """车辆基本安全消息 (BSM / CAM): 位置, 速度, 朝向, 所在车道, 前方信号灯 (由 obs['vehicle'][id] 生成)"""
    return {
        "id": vehicle["id"],
        "time": time,
        "position": tuple(vehicle["position"]),
        "speed": vehicle["speed"],
        "heading": vehicle["heading"],
        "lane_id": vehicle["lane_id"],
        "next_tls": [tuple(t) for t in vehicle.get("next_tls", ())][:1],
    }
