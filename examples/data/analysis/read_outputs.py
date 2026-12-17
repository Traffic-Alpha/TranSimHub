"""
读取 simulate.py 生成的各种 SUMO 输出, 演示每个读取器的常用用法.
每个读取器的数据都在 .df (pandas.DataFrame) 中; read_output() 按根元素自动选择读取器.
"""

from pathlib import Path

import pandas as pd

from tshub.data.analysis import (
    Detector,
    Fcd,
    MeanData,
    Queue,
    Routes,
    Statistics,
    Summary,
    TLSProgram,
    TripInfo,
    read_output,
)

OUT = Path(__file__).resolve().parent / "_outputs"
pd.set_option("display.width", 160, "display.max_columns", 12)

if __name__ == "__main__":
    # 自动识别: 每个输出文件对应的读取器和行数
    for path in sorted(OUT.glob("*.out.xml")):
        print(f"{path.name:42s} -> {read_output(path)!r}")

    # tripinfo: 全部车辆, 以及按车辆类型的统计 (可 .to_csv() 保存)
    trips = TripInfo(OUT / "tripinfo.out.xml")
    print(trips.describe(["duration", "waitingTime", "timeLoss", "fuel_abs"]).round(2))
    print(trips.describe("waitingTime", by="vType").round(2))

    # 整个仿真的统计
    stats = Statistics(OUT / "statistic.out.xml")
    print("mean trip duration:", stats.get("vehicleTripStatistics", "duration"), "s")

    # 每一步的汇总与排队
    summary = Summary(OUT / "summary.out.xml")
    print(summary.df[["time", "running", "halting", "meanSpeed"]].tail(3))
    print("max total queue length:", Queue(OUT / "queue.out.xml").total().max(), "m")

    # 轨迹
    fcd = Fcd(OUT / "fcd.out.xml")
    first = fcd.df["id"].iloc[0]
    print(fcd.trajectory(first)[["time", "x", "y", "speed", "lane"]].head(3))

    # 路段 / 车道 / 探测器的周期统计
    edges = MeanData(OUT / "edgedata.out.xml")
    print(edges.df.groupby("id")[["speedRelative", "density"]].mean().round(2).head())
    lanes = MeanData(OUT / "lanedata.out.xml")
    print(lanes.df[["begin", "edge", "id", "speed", "occupancy"]].head(3))
    e2 = Detector(OUT / "e2.out.xml")
    print(e2.describe("maxJamLengthInMeters").round(2))

    # 信号灯: 按周期整理实际运行的相位
    program = TLSProgram(OUT / "SaveTLSProgram_htddj_gsndj.out.xml")
    print(program.phase_table("htddj_gsndj").head(3))

    # route: 经过某段路线的车辆, 按出发时间每 60 s 计数
    routes = Routes(OUT / "vehroute.out.xml")
    print(routes.departures("gsndj_s4 gsndj_s5", "gsndj_n7 gsndj_n6", interval=60).head())
