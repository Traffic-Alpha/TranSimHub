"""
@Author: WANG Maonan
@Date: 2026-11-08
@Description: SUMO 输出的常用图 (matplotlib, 保存为图片).
+ plot_lines: 若干条时间序列画在同一坐标轴上 (例如 Summary 的 running/halting, Queue.total(), Routes.departures());
+ plot_phase_shares: 信号灯每个周期中各相位时长的占比 (堆叠柱), 数据来自 TLSProgram.cycles().
配色为固定顺序的分类色 (色盲友好, 相邻颜色可区分), 颜色跟随系列而不是排序.
@LastEditTime: 2026-11-08
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd

# 分类色, 按顺序使用, 不循环 (超过 8 个系列应该合并或分图)
SERIES_COLORS = ("#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948")
TEXT, MUTED, GRID, SURFACE = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"


def _axes(title: str, xlabel: str, ylabel: str, size=(8, 4.5)):
    fig, ax = plt.subplots(figsize=size, facecolor=SURFACE)
    ax.set_facecolor(SURFACE)
    ax.set_title(title, loc="left", color=TEXT, fontsize=12)
    ax.set_xlabel(xlabel, color=MUTED)
    ax.set_ylabel(ylabel, color=MUTED)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=MUTED)
    return fig, ax


def _save(fig, path: str | Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(path, dpi=150, facecolor=SURFACE)
    plt.close(fig)
    return path


def plot_lines(
    series: dict[str, pd.Series],
    path: str | Path,
    title: str = "",
    xlabel: str = "Time (s)",
    ylabel: str = "",
) -> Path:
    """把若干 Series (index 为 x, 值为 y) 画成折线, 同一坐标轴 (量纲不同的指标请分开画)."""

    if len(series) > len(SERIES_COLORS):
        raise ValueError(f"SIM: 最多 {len(SERIES_COLORS)} 条线, 请合并或分图.")
    fig, ax = _axes(title, xlabel, ylabel)
    try:
        for color, (label, values) in zip(SERIES_COLORS, series.items()):
            ax.plot(values.index, values.to_numpy(), color=color, linewidth=2, label=label)
        if len(series) > 1:
            ax.legend(frameon=False, labelcolor=TEXT)
        return _save(fig, path)
    finally:
        plt.close(fig)


def plot_phase_shares(
    cycles: pd.DataFrame,
    path: str | Path,
    labels: Sequence[str] | None = None,
    title: str = "Phase duration share per cycle",
) -> Path:
    """各周期内相位时长占比的堆叠柱; cycles 为 TLSProgram.cycles(tls) 的结果 (一个信号灯).

    Args:
        labels: 相位名称 (按周期内顺序), 默认 'Phase 1', 'Phase 2' ...; 黄灯等过渡相位也会画出.
    """

    if cycles.empty or "tls" not in cycles.columns:
        raise ValueError("SIM: cycles 为空, 无法绘制相位占比图.")
    if cycles["tls"].nunique() != 1:
        raise ValueError("SIM: plot_phase_shares 一次只画一个信号灯, 请用 cycles(tls) 选择.")
    cycles = cycles[cycles["complete"]]
    if cycles.empty:
        raise ValueError("SIM: 没有完整周期, 无法绘制相位占比图.")
    table = cycles.pivot(index="cycle", columns="phase", values="share")
    starts = cycles.groupby("cycle")["start"].min().reindex(table.index) / 60.0
    if len(table.columns) > len(SERIES_COLORS):
        raise ValueError(f"SIM: 相位超过 {len(SERIES_COLORS)} 个, 请先合并过渡相位.")
    if labels is not None:
        labels = list(labels)
        if len(labels) != len(table.columns):
            raise ValueError(f"SIM: labels 长度 ({len(labels)}) 必须等于相位数 ({len(table.columns)}).")
    else:
        labels = [f"Phase {p + 1}" for p in table.columns]
    if "cycle_length" in cycles.columns:
        widths = (cycles.groupby("cycle")["cycle_length"].first().reindex(table.index) / 60.0 * 0.9).clip(
            lower=1e-6
        )
    else:
        widths = (starts.diff().median() if len(starts) > 1 else 1.0) * 0.9
    fig, ax = _axes(title, "Cycle start (min)", "Share of cycle")
    try:
        bottom = pd.Series(0.0, index=table.index)
        for color, label, phase in zip(SERIES_COLORS, labels, table.columns):
            ax.bar(
                starts,
                table[phase],
                width=widths,
                bottom=bottom,
                color=color,
                label=label,
                edgecolor=SURFACE,
                linewidth=1,
                align="edge",
            )
            bottom += table[phase]
        ax.set_ylim(0, 1)
        ax.legend(
            frameon=False,
            labelcolor=TEXT,
            ncol=min(len(labels), 4),
            loc="upper center",
            bbox_to_anchor=(0.5, -0.15),
        )
        return _save(fig, path)
    finally:
        plt.close(fig)
