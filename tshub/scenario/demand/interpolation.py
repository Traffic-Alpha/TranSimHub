"""
@Author: WANG Maonan
@Date: 2023-08-31 17:01:13
@Description: 时间分段流量 / 转向比的展开与平滑插值 (按分钟粒度).
LastEditTime: 2026-12-11
"""

from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import TypeVar

import numpy as np

K = TypeVar("K")


def _validate_intervals(intervals: Sequence[int]) -> list[int]:
    if not intervals:
        raise ValueError("SIM: intervals 不能为空。")
    result: list[int] = []
    for item in intervals:
        if isinstance(item, bool) or not isinstance(item, (int, np.integer)):
            if isinstance(item, (float, np.floating)) and float(item).is_integer():
                item = int(item)
            else:
                raise TypeError(f"SIM: intervals 中的每个元素必须是正整数分钟数, 当前包含 {item!r}.")
        val = int(item)
        if val <= 0:
            raise ValueError(f"SIM: intervals 中的每个元素必须大于 0, 当前包含 {val}.")
        result.append(val)
    return result


def repeat_values(values: Sequence[float], intervals: Sequence[int]) -> list[float]:
    """按每个阶段的持续时间 (分钟) 重复对应的值."""
    vals = [float(v) for v in values]
    periods = _validate_intervals(intervals)
    if len(vals) != len(periods):
        raise ValueError(f"SIM: values 长度 ({len(vals)}) 与 intervals 长度 ({len(periods)}) 不一致。")
    out: list[float] = []
    for num, count in zip(vals, periods):
        out.extend([num] * count)
    return out


def interpolate_values(
    values: Sequence[float],
    intervals: Sequence[int],
    decimals: int | None = None,
) -> list[float]:
    """在每个时间段中点建立线性插值曲线, 返回逐分钟平滑值列表."""
    vals = [float(v) for v in values]
    periods = _validate_intervals(intervals)
    if len(vals) != len(periods):
        raise ValueError(f"SIM: values 长度 ({len(vals)}) 与 intervals 长度 ({len(periods)}) 不一致。")

    cum = [0.0]
    for dur in periods:
        cum.append(cum[-1] + dur)
    midpoints = [(cum[i] + cum[i + 1]) / 2.0 for i in range(len(periods))]
    out = np.interp(np.arange(int(cum[-1])), midpoints, vals).tolist()
    if decimals is not None:
        out = [round(v, decimals) for v in out]
    return out


def expand_series[K](
    series: Mapping[K, Sequence[float]],
    intervals: Sequence[int],
    smooth: bool = False,
) -> tuple[list[int], dict[K, list[float]]]:
    """将 ``{key: [v_0, v_1, ...]}`` 展开到逐分钟; ``smooth=True`` 时线性平滑, 否则重复.

    返回新的 ``(minute_intervals, expanded_dict)``, 不修改输入.
    """
    periods = _validate_intervals(intervals)
    minute_intervals = [1] * sum(periods)
    expanded: dict[K, list[float]] = {}
    for key, values in series.items():
        expanded[key] = interpolate_values(values, periods) if smooth else repeat_values(values, periods)
    return minute_intervals, expanded


def plot_interpolation(
    values: Sequence[float],
    intervals: Sequence[int],
    smooth_values: Sequence[float] | None = None,
    save_path: str | Path | None = None,
) -> None:
    """可视化原始分段数值与平滑插值曲线 (按需懒导入 matplotlib)."""
    # Plotting is optional for demand generation.
    import matplotlib.pyplot as plt  # noqa: PLC0415

    repeated = repeat_values(values, intervals)
    smoothed = list(smooth_values) if smooth_values is not None else interpolate_values(values, intervals)
    if len(smoothed) != len(repeated):
        raise ValueError(
            f"SIM: smooth_values 长度 ({len(smoothed)}) 与 sum(intervals) ({len(repeated)}) 不一致。"
        )
    t = np.arange(len(smoothed))
    fig, ax = plt.subplots()
    try:
        ax.plot(t, repeated, "o-", label="Original")
        ax.plot(t, smoothed, "s-", label="Smoothed")
        ax.set_title("Comparison of Interpolation Results")
        ax.set_xlabel("Time (min)")
        ax.legend()
        if save_path is not None:
            path = Path(save_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            fig.savefig(path, bbox_inches="tight")
        else:
            plt.show()
    finally:
        plt.close(fig)
