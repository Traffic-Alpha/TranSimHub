"""
@Author: WANG Maonan
@Date: 2024-03-24 15:07:32
@Description: 读取和分析 SUMO 的输出文件.
所有读取器都继承 base.SumoOutput: 读取后数据在 .df (pandas.DataFrame), .describe() 给出统计量;
read_output(path) 按文件的根元素自动选择读取器. 支持的输出见 outputs.py 开头的表格.

    from tshub.data.analysis import TripInfo, read_output
    trips = TripInfo("tripinfo.out.xml")
    trips.describe(["duration", "waitingTime"], by="vType")
    fcd = read_output("fcd.out.xml")          # -> Fcd
@LastEditTime: 2026-11-08
"""

from tshub.data.analysis.base import SumoOutput, describe, read_output
from tshub.data.analysis.outputs import (
    Detector,
    Fcd,
    MeanData,
    Queue,
    Routes,
    Statistics,
    Summary,
    TLSProgram,
    TLSStates,
    TLSSwitches,
    TripInfo,
)

__all__ = [
    "SumoOutput",
    "describe",
    "read_output",
    "TripInfo",
    "Fcd",
    "Summary",
    "Queue",
    "Statistics",
    "MeanData",
    "Detector",
    "TLSProgram",
    "TLSStates",
    "TLSSwitches",
    "Routes",
]
