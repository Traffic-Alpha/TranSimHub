"""Channel, radio and node selection settings for V2X."""

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

from tshub.sim.v2x.channels import A2GParams, RadioParams, default_radios


@dataclass
class V2XConfig:
    """v2x 消息信道 (见 tshub.sim.v2x). 默认参数: 5.9 GHz, 10 MHz (C-V2X 的典型设置, 3GPP TR 36.885 的仿真带宽)"""

    vehicles: str | Sequence[str] = (
        "controlled"  # 联网车辆: 'controlled' 受控车辆 / 'all' 所有车辆 / id 的列表
    )
    rsu: None | str | dict[str, Sequence[float]] = (
        "traffic_light"  # 路侧单元: 'traffic_light' 每个信号灯路口一个 / {id: (x, y[, z])} / None
    )
    periodic: Sequence[Any] = ()  # 周期消息, 见 tshub.sim.v2x.Periodic
    carrier_ghz: float = 5.9  # 载波频率 (GHz)
    bandwidth_hz: float = 10e6  # 带宽 B (Hz)
    max_range: float = 1000.0  # 最大通信距离 (m), 超过时收不到
    broadcast_rate_bps: float = 6e6  # 广播的固定速率 (bit/s)
    min_snr_db: float = 0.0  # 单播建立连接需要的最低瞬时 SNR (dB)
    max_spectral_efficiency: float = 5.5  # 单播的最大频谱效率 (bit/s/Hz), 约为 64QAM 的最高码率
    shadowing: bool = True  # 是否加入阴影衰落
    radio: dict[str, dict[str, float]] | None = (
        None  # 修改某类节点的无线参数, 例如 {'rsu': {'tx_power_dbm': 30}}
    )
    a2g: dict[str, float] | None = None  # 空对地模型的环境参数, 见 tshub.sim.v2x.A2GParams (默认 urban)
    # 阴影衰落与快衰落的随机数由 env.reset 的种子派生, 不在这里设置

    def __post_init__(self) -> None:
        if isinstance(self.vehicles, str):
            if self.vehicles not in ("all", "controlled"):
                raise ValueError(
                    f"V2XConfig.vehicles 为字符串时只能是 'all' 或 'controlled', 现在是 {self.vehicles!r}."
                )
        elif isinstance(self.vehicles, (bytes, bytearray)) or not isinstance(self.vehicles, Sequence):
            raise TypeError(
                f"V2XConfig.vehicles 需要是 'all', 'controlled' 或车辆 id 序列, 现在是 {type(self.vehicles).__name__}."
            )
        if self.rsu is not None and self.rsu != "traffic_light":
            if isinstance(self.rsu, str):
                raise ValueError(f"V2XConfig.rsu 为字符串时只能是 'traffic_light', 现在是 {self.rsu!r}.")
            if not isinstance(self.rsu, Mapping):
                raise TypeError(
                    f"V2XConfig.rsu 需要是 'traffic_light'、Mapping 或 None, 现在是 {type(self.rsu).__name__}."
                )
        if not all(
            math.isfinite(x)
            for x in (
                self.carrier_ghz,
                self.bandwidth_hz,
                self.broadcast_rate_bps,
                self.min_snr_db,
                self.max_spectral_efficiency,
            )
        ):
            raise ValueError("Radio parameters must be finite")
        if self.carrier_ghz <= 0:
            raise ValueError(f"V2XConfig.carrier_ghz 需要大于 0, 现在是 {self.carrier_ghz}.")
        if self.bandwidth_hz <= 0:
            raise ValueError(f"V2XConfig.bandwidth_hz 需要大于 0, 现在是 {self.bandwidth_hz}.")
        if self.broadcast_rate_bps <= 0:
            raise ValueError(f"V2XConfig.broadcast_rate_bps 需要大于 0, 现在是 {self.broadcast_rate_bps}.")
        if self.max_spectral_efficiency <= 0:
            raise ValueError(
                f"V2XConfig.max_spectral_efficiency 需要大于 0, 现在是 {self.max_spectral_efficiency}."
            )
        if math.isnan(self.max_range) or self.max_range < 0:
            raise ValueError(f"V2XConfig.max_range 不能为负数, 现在是 {self.max_range}.")

    def radios(self):
        radios = default_radios()
        for kind, params in (self.radio or {}).items():
            if kind not in radios:
                raise ValueError(f"V2XConfig.radio 的 key 需要是 {list(radios)}, 现在是 {kind!r}.")
            radios[kind] = RadioParams(**{**radios[kind].__dict__, **params})
        return radios

    def a2g_params(self):
        return A2GParams(**(self.a2g or {}))
