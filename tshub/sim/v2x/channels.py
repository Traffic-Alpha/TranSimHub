"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 无线信道模型: 由两个节点的位置得到 SNR, 再得到能否收到与传输速率
节点有三类: vehicle (车载单元, 天线在车顶), rsu (路侧单元, 默认在信号灯路口), aircraft (无人机).
按两端的类型选择路径损耗模型 (d 为三维距离, 单位 m; fc 为载波频率, 单位 GHz):

+ v2v (vehicle - vehicle): WINNER+ B1 视距模型, 3GPP TR 36.885 附录 A 的 V2V 城市场景:
      PL = 22.7 * log10(d) + 41 + 20 * log10(fc / 5)          阴影 sigma = 3 dB, 去相关距离 10 m
+ v2i (vehicle / rsu 之间的地面链路): 3GPP TR 36.885 中车辆与基站的城市模型
  (也是 Liang et al., "Spectrum Sharing in Vehicular Networks Based on Multi-Agent RL", IEEE JSAC 2019 使用的设置):
      PL = max(128.1 + 37.6 * log10(d / 1000), FSPL(d))        阴影 sigma = 8 dB, 去相关距离 50 m
  (原模型适用于几十米以上, 近距离时会小于自由空间损耗, 所以不小于 FSPL)
+ a2g (aircraft - vehicle / rsu): Al-Hourani et al., "Optimal LAP Altitude for Maximum Coverage", IEEE WCL 2014.
  视距 (LoS) 的概率随仰角 theta (度) 增大, 平均路径损耗为 LoS / NLoS 两种情况的加权:
      P_LoS(theta) = 1 / (1 + a * exp(-b * (theta - a)))
      PL = FSPL(d) + P_LoS * eta_LoS + (1 - P_LoS) * eta_NLoS
  城市环境 a = 9.61, b = 0.16, eta_LoS = 1 dB, eta_NLoS = 20 dB (论文中 urban 的参数, 2 GHz).
+ a2a (aircraft - aircraft): 空中基本是视距, 使用自由空间损耗 FSPL.
  自由空间损耗 (Friis): FSPL = 20*log10(4*pi*d*f/c) = 20*log10(d) + 20*log10(f[Hz]) - 147.55

平均 SNR (dB) = P_tx + G_tx + G_rx - PL - S - N,   N = -174 + 10*log10(B) + NF_rx
    -174 dBm/Hz 为 290 K 时的热噪声功率谱密度 kT, B 为带宽, NF_rx 为接收端的噪声系数.
阴影衰落 S (Gudmundson, Electronics Letters 1991, 3GPP TR 36.885 也采用), 每条链路保存上一次的值:
    S_t = rho * S_{t-1} + sqrt(1 - rho^2) * N(0, sigma^2),   rho = exp(-Δd / d_corr)
    Δd 为两次计算之间两个端点移动距离之和; 两端都不动时 rho = 1, 阴影衰落保持不变.
快衰落: 瑞利衰落, 瞬时 SNR gamma = gamma_bar * X, X ~ Exp(1) (每条消息抽样一次, 即 block fading).
LastEditTime: 2026-11-25
"""

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

KINDS = ("vehicle", "rsu", "aircraft")
THERMAL_NOISE_DBM_HZ = -174.0  # 290 K 时的热噪声功率谱密度 kT (dBm/Hz)


@dataclass
class RadioParams:
    """一类节点的无线参数 (默认值来自 3GPP TR 36.885 的仿真设置: 车辆 23 dBm / 3 dBi / 9 dB)"""

    tx_power_dbm: float = 23.0  # 发射功率 (dBm)
    antenna_gain_dbi: float = 3.0  # 天线增益 (dBi)
    noise_figure_db: float = 9.0  # 接收端噪声系数 (dB)
    antenna_height: float = 1.5  # 天线相对于对象位置的高度 (m); 无人机为 0 (天线就在机身上)


def default_radios() -> dict[str, RadioParams]:
    return {
        "vehicle": RadioParams(23.0, 3.0, 9.0, 1.5),
        "rsu": RadioParams(
            23.0, 8.0, 5.0, 10.0
        ),  # 路侧单元: 天线增益 8 dBi, 噪声系数 5 dB, 架设在 10 m 高的杆上
        "aircraft": RadioParams(23.0, 3.0, 9.0, 0.0),
    }


@dataclass
class Node:
    id: str
    kind: str  # 'vehicle' / 'rsu' / 'aircraft'
    position: tuple[float, float, float]  # 天线的位置 (m)


@dataclass
class A2GParams:
    """Al-Hourani 2014 的环境参数 (默认 urban)"""

    a: float = 9.61
    b: float = 0.16
    eta_los_db: float = 1.0
    eta_nlos_db: float = 20.0


def fspl_db(distance: float, fc_ghz: float) -> float:
    """自由空间损耗 (Friis): 20*log10(d) + 20*log10(f) + 20*log10(4*pi/c), 常数项 = -147.55"""
    if distance <= 0:
        raise ValueError(f"distance 需要大于 0, 现在是 {distance}.")
    if fc_ghz <= 0:
        raise ValueError(f"fc_ghz 需要大于 0, 现在是 {fc_ghz}.")
    return 20 * math.log10(distance) + 20 * math.log10(fc_ghz * 1e9) - 147.5582278139513


def link_kind(kind_a: str, kind_b: str) -> str:
    """按两端的类型选择模型: 有一端是飞行器时为 a2g / a2a, 两端都是车为 v2v, 其余地面链路为 v2i"""
    kinds = {kind_a, kind_b}
    if kinds == {"aircraft"}:
        return "a2a"
    if "aircraft" in kinds:
        return "a2g"
    if kinds == {"vehicle"}:
        return "v2v"
    return "v2i"


class ChannelModel:
    """计算两个节点之间的平均 SNR, 并保存每条链路的阴影衰落"""

    SHADOW = {
        "v2v": (3.0, 10.0),
        "v2i": (8.0, 50.0),
        "a2g": (0.0, 50.0),
        "a2a": (0.0, 50.0),
    }  # (sigma dB, 去相关距离 m)

    def __init__(
        self,
        fc_ghz: float,
        bandwidth_hz: float,
        radios: dict[str, RadioParams],
        a2g: A2GParams,
        rng: np.random.Generator,
        shadowing: bool = True,
    ) -> None:
        self.fc_ghz, self.bandwidth_hz = fc_ghz, bandwidth_hz
        self.radios, self.a2g, self.rng, self.shadowing = radios, a2g, rng, shadowing
        # 每条链路 (无向) 的阴影衰落: key -> (S, 端点 a 的位置, 端点 b 的位置, 计算的时间)
        self._shadow: dict[tuple[str, str], tuple[float, tuple, tuple, float]] = {}
        self._links_of: dict[str, set[tuple[str, str]]] = {}  # 节点 -> 与它有关的链路, 节点离开时按它删除

    def path_loss(self, a: Node, b: Node) -> float:
        """路径损耗 (dB), 模型见文件开头; 距离至少取 1 m 避免 log(0)"""
        d = max(1.0, math.dist(a.position, b.position))
        kind = link_kind(a.kind, b.kind)
        if kind == "v2v":
            return 22.7 * math.log10(d) + 41 + 20 * math.log10(self.fc_ghz / 5)
        if kind == "v2i":  # 宏蜂窝模型在几十米以内会小于自由空间损耗 (超出适用范围), 取两者的较大值
            return max(128.1 + 37.6 * math.log10(d / 1000), fspl_db(d, self.fc_ghz))
        if kind == "a2a":
            return fspl_db(d, self.fc_ghz)
        # a2g: 仰角 theta = asin(高度差 / 距离) (度)
        theta = math.degrees(math.asin(min(1.0, abs(a.position[2] - b.position[2]) / d)))
        p = self.a2g
        p_los = 1.0 / (1.0 + p.a * math.exp(-p.b * (theta - p.a)))
        return fspl_db(d, self.fc_ghz) + p_los * p.eta_los_db + (1 - p_los) * p.eta_nlos_db

    def noise_dbm(self, receiver: Node) -> float:
        """接收端的噪声功率 N = -174 + 10*log10(B) + NF_rx (dBm)"""
        return (
            THERMAL_NOISE_DBM_HZ
            + 10 * math.log10(self.bandwidth_hz)
            + self.radios[receiver.kind].noise_figure_db
        )

    def shadow(self, a: Node, b: Node, time: float, update: bool = True) -> float:
        """链路 a-b 的阴影衰落 (dB), Gudmundson 相关模型; 同一时刻多次查询返回同一个值

        update=False 只查询, 不抽样也不保存 (返回上一次的值, 没有时为均值 0), 不改变随机数的状态,
        所以规划时查询链路 (V2XModule.link) 不会影响之后的丢包结果.
        """
        sigma, d_corr = self.SHADOW[link_kind(a.kind, b.kind)]
        if not self.shadowing or sigma <= 0:
            return 0.0
        key = (a.id, b.id) if a.id < b.id else (b.id, a.id)
        if not update:
            return self._shadow[key][0] if key in self._shadow else 0.0
        pa, pb = (a.position, b.position) if a.id < b.id else (b.position, a.position)
        if key not in self._shadow:  # 第一次: 从 N(0, sigma^2) 中抽样
            self._links_of.setdefault(key[0], set()).add(key)
            self._links_of.setdefault(key[1], set()).add(key)
            value = float(self.rng.normal(0.0, sigma))
        else:
            last, last_a, last_b, last_time = self._shadow[key]
            if last_time == time:
                return last
            moved = math.dist(pa, last_a) + math.dist(pb, last_b)  # 两个端点移动距离之和
            if moved == 0.0:
                value = last
            else:
                rho = math.exp(-moved / d_corr)
                value = rho * last + math.sqrt(max(0.0, 1.0 - rho * rho)) * float(self.rng.normal(0.0, sigma))
        self._shadow[key] = (value, pa, pb, time)
        return value

    def mean_snr_db(self, tx: Node, rx: Node, time: float, update: bool = True) -> float:
        """平均 SNR (dB) = P_tx + G_tx + G_rx - PL - S - N; update=False 时只查询阴影衰落 (见 shadow)"""
        rt, rr = self.radios[tx.kind], self.radios[rx.kind]
        received = (
            rt.tx_power_dbm
            + rt.antenna_gain_dbi
            + rr.antenna_gain_dbi
            - self.path_loss(tx, rx)
            - self.shadow(tx, rx, time, update)
        )
        return received - self.noise_dbm(rx)

    def sample_snr(self, mean_snr_db: float) -> float:
        """瑞利衰落下的瞬时 SNR (线性值): gamma = gamma_bar * X, X ~ Exp(1)"""
        return 10 ** (mean_snr_db / 10) * float(self.rng.exponential(1.0))

    def forget(self, node_ids: Sequence[str]) -> None:
        """节点离开后删除相关链路的阴影衰落, 避免一直占用内存"""
        for node_id in node_ids:
            for key in self._links_of.pop(node_id, ()):
                self._shadow.pop(key, None)
                other = key[1] if key[0] == node_id else key[0]
                self._links_of.get(other, set()).discard(key)


def outage_probability(mean_snr_db: float, rate_bps: float, bandwidth_hz: float) -> float:
    """瑞利衰落下以固定速率 R 传输的中断概率 (收不到的概率)

    瞬时 SNR gamma 服从均值为 gamma_bar 的指数分布; 香农容量 B * log2(1 + gamma) < R 时无法解码:
        P_out = P(gamma < 2^(R/B) - 1) = 1 - exp(-(2^(R/B) - 1) / gamma_bar)
    """
    if bandwidth_hz <= 0:
        raise ValueError(f"bandwidth_hz 需要大于 0, 现在是 {bandwidth_hz}.")
    if rate_bps <= 0:
        return 0.0
    spectral_eff = rate_bps / bandwidth_hz
    if spectral_eff > 1000.0:
        return 1.0
    threshold = 2.0**spectral_eff - 1.0
    snr_exp = mean_snr_db / 10.0
    if snr_exp < -300.0:
        return 1.0
    if snr_exp > 300.0:
        return 0.0
    snr_linear = 10.0**snr_exp
    if snr_linear <= 0.0:
        return 1.0
    return 1.0 - math.exp(-threshold / snr_linear)


def shannon_rate(snr_linear: float, bandwidth_hz: float, max_spectral_efficiency: float) -> float:
    """速率 R = B * min(log2(1 + SNR), 最大频谱效率) (bit/s); 实际的调制编码达不到香农极限, 用最大频谱效率截断"""
    return bandwidth_hz * min(math.log2(1 + snr_linear), max_spectral_efficiency)
