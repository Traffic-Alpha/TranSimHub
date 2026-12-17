"""
@Author: WANG Maonan
@Date: 2026-11-08
@Description: 常用 SUMO 输出文件的读取器 (都基于 base.SumoOutput, 数据在 .df 中).
输出格式见 https://sumo.dlr.de/docs/Simulation/Output/index.html

| 读取器        | SUMO 输出 (开启方式)                                            | 每行是                     |
|---------------|-----------------------------------------------------------------|----------------------------|
| TripInfo      | --tripinfo-output (+ emission device)                           | 一辆车/一个行人的一次出行  |
| Fcd           | --fcd-output                                                     | 某时刻的一辆车/一个行人    |
| Summary       | --summary-output / --person-summary-output                      | 一个仿真步的全网汇总       |
| Queue         | --queue-output                                                   | 某时刻一条车道的排队       |
| Statistics    | --statistic-output                                               | 整个仿真的一个统计量       |
| MeanData      | additional 中的 <edgeData>/<laneData>                            | 一个统计周期的一条路段/车道|
| Detector      | additional 中的 E1 (inductionLoop) / E2 (laneAreaDetector) / E3 | 一个统计周期的一个探测器   |
| TLSProgram    | <timedEvent type="SaveTLSProgram">                               | 实际运行的一个相位         |
| TLSStates     | <timedEvent type="SaveTLSStates"/"SaveTLSSwitchStates">          | 一次信号状态 (变化)        |
| TLSSwitches   | <timedEvent type="SaveTLSSwitchTimes">                           | 一个连接的一段绿灯         |
| Routes        | route 文件 / --vehroute-output                                   | 一辆车/一个行人/一个 flow  |

信号灯和 meandata 的 additional 文件可以用 tshub.scenario.detectors 中的工具生成.
@LastEditTime: 2026-11-08
"""

from __future__ import annotations

import logging
import xml.etree.ElementTree as ET

import pandas as pd

from tshub.data.analysis.base import SumoOutput

logger = logging.getLogger(__name__)


class TripInfo(SumoOutput):
    """--tripinfo-output. 车辆一行 (kind='tripinfo'), <emissions> 的属性 (fuel_abs, CO2_abs ...) 并入同一行;
    行人一行 (kind='personinfo'), 各段 (walk/ride/stop...) 的 duration/routeLength/timeLoss/waitingTime 求和,
    arrival 取最后一段的到达时间. 没有到达的车辆 (tripinfo-output.write-unfinished) 的 arrival 为 -1.
    """

    ROOTS = ("tripinfos",)
    RECORDS = ("tripinfo", "personinfo")
    MERGE = {"emissions": ""}
    PERSON_SUMS = ("duration", "routeLength", "timeLoss", "waitingTime")

    def _row(self, elem: ET.Element) -> dict:
        if elem.tag == "tripinfo":
            return super()._row(elem)
        row = dict(elem.attrib)
        stages = list(elem)
        row["stages"] = " ".join(stage.tag for stage in stages)
        for key in self.PERSON_SUMS:
            row[key] = sum(float(stage.get(key, 0) or 0) for stage in stages)
        if stages:
            row["arrival"] = stages[-1].get("arrival", -1)
        return row

    @property
    def vehicles(self) -> pd.DataFrame:
        return self.df[self.df["kind"] == "tripinfo"] if len(self.df) else self.df

    @property
    def persons(self) -> pd.DataFrame:
        return self.df[self.df["kind"] == "personinfo"] if len(self.df) else self.df


class Fcd(SumoOutput):
    """--fcd-output: 每一步每个对象的位置 (x, y, angle, speed, lane/edge, pos ...), time 列来自 <timestep>."""

    ROOTS = ("fcd-export",)
    RECORDS = ("vehicle", "person", "container")
    CONTEXT = {"timestep": {"time": "time"}}

    def trajectory(self, object_id: str) -> pd.DataFrame:
        """一个对象按时间排序的轨迹."""
        if not len(self.df) or "id" not in self.df.columns:
            return self.df.copy()
        sub = self.df[self.df["id"] == str(object_id)]
        return sub.sort_values("time") if "time" in sub.columns else sub


class Summary(SumoOutput):
    """--summary-output (车辆) 或 --person-summary-output (行人): 每一步一行, 例如 running/halting/meanSpeed."""

    ROOTS = ("summary", "personSummary")
    RECORDS = ("step",)


class Queue(SumoOutput):
    """--queue-output: 每一步每条有排队的车道一行 (queueing_time, queueing_length ...)."""

    ROOTS = ("queue-export",)
    RECORDS = ("lane",)
    CONTEXT = {"data": {"timestep": "time"}}

    def total(self, column: str = "queueing_length") -> pd.Series:
        """每一步全部车道的合计 (例如总排队长度, 单位 m)."""
        return self.df.groupby("time")[column].sum() if len(self.df) else pd.Series(dtype=float)


class Statistics(SumoOutput):
    """--statistic-output: 整个仿真的统计. 每个统计量一行 (section, attribute, value),
    例如 section='vehicleTripStatistics', attribute='duration'. 用 get() 或 sections 取值."""

    ROOTS = ("statistics",)

    def _records(self):
        root = ET.parse(self.path).getroot()
        for section in root:
            for key, value in section.attrib.items():
                yield {"section": section.tag, "attribute": key, "value": _number(value)}

    @property
    def sections(self) -> dict[str, dict[str, object]]:
        """{section: {attribute: value}}"""
        result: dict[str, dict[str, object]] = {}
        for row in self.df.itertuples(index=False):
            result.setdefault(row.section, {})[row.attribute] = row.value
        return result

    def get(self, section: str, attribute: str, default=None):
        return self.sections.get(section, {}).get(attribute, default)


class MeanData(SumoOutput):
    """<edgeData>/<laneData> 输出: 每个统计周期 (begin, end) 每条路段一行; laneData 时每条车道一行,
    edge 列为所在路段. 常用列: speed, speedRelative, density, occupancy, waitingTime, entered, left."""

    ROOTS = ("meandata",)
    RECORDS = ("edge", "lane")
    CONTEXT = {"interval": {"begin": "begin", "end": "end", "id": "interval"}, "edge": {"id": "edge"}}

    def _finalize(self, df: pd.DataFrame) -> pd.DataFrame:
        if not len(df):
            return df
        if (df["kind"] == "lane").any():  # laneData: <edge> 只是容器
            df = df[df["kind"] == "lane"]
        else:  # edgeData: 路段名就在 id 中
            df = df.drop(columns=[c for c in ("edge",) if c in df.columns])
        return df.drop(columns="kind").reset_index(drop=True)


class Detector(SumoOutput):
    """E1/E2/E3 探测器输出: 每个周期每个探测器一行 (id, begin, end + 各探测器的指标).
    E1: nVehContrib, flow (veh/h), occupancy (%), speed; E2: meanSpeed, meanOccupancy, maxJamLengthInMeters ...;
    E3: meanTravelTime, meanHaltsPerVehicle, vehicleSum ... (E1 instantInductionLoop 的 instantOut 也会读入)."""

    ROOTS = ("detector", "instantE1")
    RECORDS = ("interval", "instantOut")


class TLSProgram(SumoOutput):
    """SaveTLSProgram: 信号灯实际运行过的相位, 按时间顺序每个相位一行 (tls, programID, duration, state)."""

    ROOTS = ("additional",)
    RECORDS = ("phase",)
    CONTEXT = {"tlLogic": {"id": "tls", "programID": "programID"}}

    def cycles(self, tls: str | None = None) -> pd.DataFrame:
        """按周期整理相位: 以第一个相位的 state 再次出现作为新周期的开始.

        只适用于相位按固定顺序循环的控制 (固定配时, 或只调整相位时长的动作);
        不按顺序切换相位 (例如 choose next phase) 时周期没有意义, 会给出警告.

        Returns:
            每个相位一行: tls, cycle (第几个周期), phase (周期内序号), state, start (s), duration (s),
            cycle_length (s, 所在周期总时长), share (相位时长 / 周期时长), complete (周期是否完整).
        """
        columns = ["tls", "cycle", "phase", "state", "start", "duration", "cycle_length", "share", "complete"]
        if not len(self.df) or not {"tls", "state", "duration"}.issubset(self.df.columns):
            return pd.DataFrame(columns=columns)

        frames = []
        for tls_id, phases in self.df.groupby("tls", sort=False):
            if tls is not None and tls_id != tls:
                continue
            states = phases["state"].tolist()
            if not states:
                continue
            # 一个周期的相位数 = 第一个 state 再次出现的位置; 未再次出现则没有闭合的完整周期
            has_repeat = states[0] in states[1:]
            size = states.index(states[0], 1) if has_repeat else len(states)
            pattern = states[:size]
            if any(state != pattern[i % size] for i, state in enumerate(states)):
                logger.warning(f"SIM: 信号灯 {tls_id} 的相位不是按固定顺序循环, 周期划分可能没有意义.")
            frame = pd.DataFrame(
                {
                    "tls": tls_id,
                    "cycle": [i // size for i in range(len(states))],
                    "phase": [i % size for i in range(len(states))],
                    "state": states,
                    "duration": phases["duration"].to_numpy(),
                }
            )
            frame["start"] = frame["duration"].cumsum() - frame["duration"]
            grouped = frame.groupby("cycle")
            cycle_length = grouped["duration"].transform("sum")
            frame["cycle_length"] = cycle_length
            frame["share"] = frame["duration"].div(cycle_length.where(cycle_length != 0))
            frame["complete"] = has_repeat & (grouped["phase"].transform("count") == size)
            frames.append(frame)
        if not frames:
            return pd.DataFrame(columns=columns)
        df = pd.concat(frames, ignore_index=True)
        return df[columns]

    def phase_table(self, tls: str, value: str = "duration", complete_only: bool = True) -> pd.DataFrame:
        """一个信号灯 周期 x 相位 的表 (value 为 'duration' 或 'share'), 列名是相位的 state."""
        df = self.cycles(tls)
        if df.empty:
            return pd.DataFrame()
        if complete_only:
            df = df[df["complete"]]
        if df.empty:
            return pd.DataFrame()
        table = df.pivot(index="cycle", columns="phase", values=value)
        table.columns = df.drop_duplicates("phase").set_index("phase").loc[table.columns, "state"]
        table.insert(0, "start", df.groupby("cycle")["start"].min())
        return table


class TLSStates(SumoOutput):
    """SaveTLSStates (每一步) / SaveTLSSwitchStates (只在变化时): time, id, programID, phase, state."""

    ROOTS = ("tlsStates",)
    RECORDS = ("tlsState",)


class TLSSwitches(SumoOutput):
    """SaveTLSSwitchTimes: 每个连接 (fromLane -> toLane) 的每段绿灯一行: begin, end, duration."""

    ROOTS = ("tlsSwitches",)
    RECORDS = ("tlsSwitch",)


class Routes(SumoOutput):
    """route 文件或 --vehroute-output: 每个 vehicle/trip/flow/person 一行; 内嵌 <route> 的属性并入
    (edges 为空格分隔的路段, vehroute 输出还有 exitTimes)."""

    ROOTS = ("routes",)
    RECORDS = ("vehicle", "trip", "flow", "person")
    MERGE = {"route": ""}

    def departures(self, *edges: str, interval: float = 60) -> pd.Series:
        """路线经过任意一组 edges (空格分隔, 需连续出现) 的车辆, 按出发时间每 interval 秒计数.
        例如 departures("gsndj_s4 gsndj_s5", "gsndj_n7 gsndj_n6") 统计南北两个方向的直行车辆.

        Returns:
            index 为区间起点 (s, 到文件中最后一个出发时间), 值为车辆数; 没有车辆的区间为 0.
        """
        if interval <= 0:
            raise ValueError(f"SIM: interval 必须大于 0, 当前为 {interval}.")
        if not len(self.df) or "edges" not in self.df.columns or "depart" not in self.df.columns:
            return pd.Series(dtype=int, name="vehicles")
        routes = " " + self.df["edges"].fillna("").astype(str).str.split().str.join(" ") + " "
        matched = pd.Series(False, index=self.df.index)
        for sequence in edges:
            normalized = " ".join(sequence.split())
            if normalized:
                matched |= routes.str.contains(f" {normalized} ", regex=False)
        all_departs = pd.to_numeric(self.df["depart"], errors="coerce").dropna()
        if all_departs.empty:
            return pd.Series(dtype=int, name="vehicles")
        last = float(all_departs.max())  # 区间覆盖整个文件, 不同路线可直接对比
        n_bins = int((last + 1e-9) // interval) + 1
        if n_bins <= 0:
            return pd.Series(dtype=int, name="vehicles")
        departs = pd.to_numeric(self.df.loc[matched, "depart"], errors="coerce").dropna()
        bin_indices = ((departs + 1e-9) // interval).astype(int)
        counts = bin_indices.value_counts().reindex(range(n_bins), fill_value=0).astype(int)
        counts.index = [i * interval for i in range(n_bins)]
        return counts.rename("vehicles")


def _number(value: str):
    try:
        return float(value)
    except ValueError:
        return value
