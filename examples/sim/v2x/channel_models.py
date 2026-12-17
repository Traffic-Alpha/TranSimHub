"""
各类链路的平均 SNR, 单播速率与广播丢包率随距离的变化 (不需要 SUMO)
+ v2v: 车 - 车 (WINNER+ B1, 3GPP TR 36.885);
+ v2i: 车 - 路侧单元 (3GPP TR 36.885 城市模型, 路侧天线 10 m);
+ a2g: 无人机 - 车 (Al-Hourani 2014), 高度 50 m 与 120 m, 横轴为水平距离;
+ a2a: 无人机 - 无人机 (自由空间).
不加阴影衰落, 画的是平均值; 结果保存为 channel_models.png.
"""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from tshub import V2XConfig
from tshub.sim.v2x import ChannelModel, Node, outage_probability, shannon_rate

output = Path(__file__).resolve().parent / "_outputs"
output.mkdir(exist_ok=True)
config = V2XConfig(shadowing=False)
channel = ChannelModel(
    config.carrier_ghz,
    config.bandwidth_hz,
    config.radios(),
    config.a2g_params(),
    np.random.default_rng(0),
    shadowing=False,
)
distances = np.linspace(10, 1000, 200)  # 水平距离 (m)


def link(kind, d):
    """(发送端, 接收端), 接收端在 x = d 处"""
    car = Node("rx", "vehicle", (d, 0, 1.5))
    return {
        "v2v": (Node("tx", "vehicle", (0, 0, 1.5)), car),
        "v2i": (Node("tx", "rsu", (0, 0, 10.0)), car),
        "a2g (50 m)": (Node("tx", "aircraft", (0, 0, 50.0)), car),
        "a2g (120 m)": (Node("tx", "aircraft", (0, 0, 120.0)), car),
        "a2a (60 m)": (Node("tx", "aircraft", (0, 0, 60.0)), Node("rx", "aircraft", (d, 0, 60.0))),
    }[kind]


fig, axes = plt.subplots(1, 3, figsize=(15, 4))
for kind in ("v2v", "v2i", "a2g (50 m)", "a2g (120 m)", "a2a (60 m)"):
    snr = np.array([channel.mean_snr_db(*link(kind, d), time=0.0) for d in distances])
    rate = [
        shannon_rate(10 ** (s / 10), config.bandwidth_hz, config.max_spectral_efficiency) / 1e6 for s in snr
    ]
    loss = [outage_probability(s, config.broadcast_rate_bps, config.bandwidth_hz) for s in snr]
    axes[0].plot(distances, snr, label=kind)
    axes[1].plot(distances, rate, label=kind)
    axes[2].plot(distances, loss, label=kind)
    print(
        f"{kind:12s} SNR at 100 / 500 / 1000 m: "
        + " / ".join(f"{channel.mean_snr_db(*link(kind, d), time=0.0):.1f}" for d in (100, 500, 1000))
        + " dB"
    )
for ax, title in zip(
    axes,
    (
        "mean SNR (dB)",
        "unicast rate at mean SNR (Mbit/s)",
        f"broadcast loss at {config.broadcast_rate_bps / 1e6:.0f} Mbit/s",
    ),
):
    ax.set_title(title)
    ax.set_xlabel("horizontal distance (m)")
    ax.grid(alpha=0.3)
axes[0].legend()
fig.tight_layout()
fig.savefig(output / "channel_models.png", dpi=120)
