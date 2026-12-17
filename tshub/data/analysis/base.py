"""
@Author: WANG Maonan
@Date: 2026-11-08
@Description: SUMO 输出文件 (XML) 读取器的基类.
SUMO 的各种输出 (tripinfo / fcd / summary / queue / meandata / 探测器 / 信号灯 ...) 结构相同:
若干层"容器"元素 (例如 fcd 的 <timestep time="..">, meandata 的 <interval begin end>)
包着一条条"记录"元素 (例如 <vehicle .../>), 数据都写在属性上. 所以读取逻辑只写一次:

    记录行 = 外层容器的属性 (context) + 记录元素自己的属性 + 指定子元素的属性 (merge)

子类只需声明:
    + ROOTS:   根元素名, read_output() 按它自动选择读取器;
    + RECORDS: 作为一行的元素名 (多个时增加 kind 列区分);
    + CONTEXT: {容器元素名: {属性: 列名}}, 复制到它内部的每一行;
    + MERGE:   {子元素名: 列名前缀}, 子元素的属性并入父记录 (例如 tripinfo 的 <emissions>).
有特殊结构的输出 (statistics) 覆盖 _row() / _finalize() 即可.

用 iterparse 流式读取并及时清理元素, 大的 fcd 文件也不会把整棵 XML 树放进内存.
@LastEditTime: 2026-11-08
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Iterable, Iterator
from pathlib import Path
from typing import ClassVar

import pandas as pd

PathLike = str | Path
STAT_COLUMNS = ["count", "mean", "std", "min", "p25", "p50", "p75", "max"]
# 名称类的列始终保持字符串, 否则 id 为 "0", "1" 的文件会被读成数字, 与其他文件对不上
TEXT_COLUMNS = {
    "id",
    "kind",
    "type",
    "vType",
    "edge",
    "lane",
    "from",
    "to",
    "edges",
    "route",
    "tls",
    "programID",
    "state",
    "departLane",
    "arrivalLane",
    "devices",
    "vaporized",
    "section",
    "attribute",
}

_REGISTRY: dict[str, type[SumoOutput]] = {}  # 根元素名 -> 读取器


class SumoOutput:
    """一个 SUMO 输出文件, 读取后的数据在 self.df (pandas.DataFrame, 每条记录一行, 数值列已转为数字)."""

    ROOTS: ClassVar[tuple[str, ...]] = ()
    RECORDS: ClassVar[tuple[str, ...]] = ()
    CONTEXT: ClassVar[dict[str, dict[str, str]]] = {}
    MERGE: ClassVar[dict[str, str]] = {}

    def __init_subclass__(cls, **kwargs) -> None:
        super().__init_subclass__(**kwargs)
        for root in cls.ROOTS:
            _REGISTRY[root] = cls

    def __init__(self, path: PathLike) -> None:
        self.path = Path(path)
        if not self.path.is_file():
            raise FileNotFoundError(f"SIM: 找不到 SUMO 输出文件 {self.path}.")
        self.df = self._finalize(_numeric(pd.DataFrame(list(self._records()))))

    def __len__(self) -> int:
        return len(self.df)

    def __repr__(self) -> str:
        return f"{type(self).__name__}({self.path.name}, rows={len(self.df)})"

    # ---------------------------------------------------------------- 解析
    def _records(self) -> Iterator[dict]:
        """按文档顺序产生每一行 (dict)."""
        context: list[tuple[str, dict]] = []  # 当前所在的容器元素及其属性 (栈)
        tagged = len(self.RECORDS) > 1
        root: ET.Element | None = None
        with open(self.path, "rb") as stream:
            for event, elem in ET.iterparse(stream, events=("start", "end")):
                tag = elem.tag
                if event == "start":
                    if root is None:
                        root = elem
                    if tag in self.CONTEXT:
                        columns = self.CONTEXT[tag]
                        context.append((tag, {columns[k]: v for k, v in elem.attrib.items() if k in columns}))
                    continue
                if tag in self.RECORDS:
                    row = {}
                    for _, values in context:
                        row.update(values)
                    if tagged:
                        row["kind"] = tag
                    row.update(self._row(elem))
                    yield row
                    elem.clear()  # 子元素已并入这一行, 释放内存
                    if not context and root is not None:
                        root.clear()
                if context and context[-1][0] == tag:
                    context.pop()
                    elem.clear()
                    if not context and root is not None:
                        root.clear()

    def _row(self, elem: ET.Element) -> dict:
        """一条记录元素 -> 一行: 自身属性 + MERGE 中子元素的属性."""
        row = dict(elem.attrib)
        for child in elem:
            prefix = self.MERGE.get(child.tag)
            if prefix is not None:
                row.update({prefix + k: v for k, v in child.attrib.items()})
        return row

    def _finalize(self, df: pd.DataFrame) -> pd.DataFrame:
        """读取后的整理 (子类按需覆盖)."""
        return df

    # ---------------------------------------------------------------- 统计
    def describe(self, columns: str | Iterable[str], by: str | None = None) -> pd.DataFrame:
        """数值列的统计量 (count, mean, std, min, 25/50/75 分位, max).

        Args:
            columns: 一个或多个列名, 例如 ['duration', 'waitingTime', 'fuel_abs'].
            by: 分组的列名, 例如 'vType'; None 时统计全部记录.

        Returns:
            不分组时每个指标一行; 分组时索引为 (指标, 分组值). 可直接 .to_csv() 保存.
        """
        return describe(self.df, columns, by)


def describe(df: pd.DataFrame, columns: str | Iterable[str], by: str | None = None) -> pd.DataFrame:
    """与 SumoOutput.describe 相同, 用于任意 DataFrame (例如筛选之后的数据)."""
    columns = [columns] if isinstance(columns, str) else list(columns)
    if not columns:
        return pd.DataFrame(columns=STAT_COLUMNS)

    def stats(values: pd.Series) -> pd.Series:
        values = pd.to_numeric(values, errors="coerce").dropna()
        return pd.Series(
            [
                values.size,
                values.mean(),
                values.std(),
                values.min(),
                values.quantile(0.25),
                values.median(),
                values.quantile(0.75),
                values.max(),
            ],
            index=STAT_COLUMNS,
        )

    if df.empty and len(df.columns) == 0:
        if by is None:
            return pd.DataFrame({c: stats(pd.Series(dtype=float)) for c in columns}).T
        return pd.DataFrame(
            columns=STAT_COLUMNS,
            index=pd.MultiIndex.from_tuples([], names=["metric", by]),
        )

    missing = [c for c in columns + ([by] if by else []) if c not in df.columns]
    if missing:
        raise KeyError(f"SIM: 列 {missing} 不在数据中, 可用的列: {list(df.columns)}.")

    if by is None:
        return pd.DataFrame({c: stats(df[c]) for c in columns}).T
    if df.empty or df[by].dropna().empty:
        return pd.DataFrame(
            columns=STAT_COLUMNS,
            index=pd.MultiIndex.from_tuples([], names=["metric", by]),
        )
    return pd.concat({c: df.groupby(by)[c].apply(stats).unstack() for c in columns}, names=["metric", by])[
        STAT_COLUMNS
    ]


def read_output(path: PathLike) -> SumoOutput:
    """按根元素自动选择读取器, 例如 <tripinfos> -> TripInfo, <fcd-export> -> Fcd."""
    path_obj = Path(path)
    if not path_obj.is_file():
        raise FileNotFoundError(f"SIM: 找不到 SUMO 输出文件 {path_obj}.")
    try:
        with open(path_obj, "rb") as stream:
            for _, elem in ET.iterparse(stream, events=("start",)):
                root = elem.tag
                break
            else:
                raise ValueError(f"SIM: {path} 是空文件.")
    except ET.ParseError as exc:
        if path_obj.stat().st_size == 0 or not path_obj.read_bytes().strip():
            raise ValueError(f"SIM: {path} 是空文件.") from exc
        raise
    if root not in _REGISTRY:
        raise ValueError(f"SIM: 不认识根元素为 <{root}> 的输出 {path}, 已支持: {sorted(_REGISTRY)}.")
    return _REGISTRY[root](path)


def _numeric(df: pd.DataFrame) -> pd.DataFrame:
    """把全部可以转为数字的列转为数字 (SUMO 把所有值都写成字符串); 名称列和混合列保持字符串."""
    for column in df.columns:
        values = df[column]
        if column in TEXT_COLUMNS or pd.api.types.is_numeric_dtype(values):
            continue
        converted = pd.to_numeric(values, errors="coerce")
        if converted.notna().sum() == values.notna().sum():
            df[column] = converted
    return df
