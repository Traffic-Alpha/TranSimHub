"""
@Author: WANG Maonan
@Date: 2023-08-24 16:13:11
@Description: 写出 SUMO <additional> 配置文件 (.add.xml):

    from tshub.scenario.detectors import write_detectors, write_meandata, write_tls_outputs
    write_detectors("berlin.net.xml", "./detectors", detectors={"e2": {"detector_length": 30}})
    write_meandata("./meandata.add.xml", edge_data_file="edgedata.out.xml")
    write_tls_outputs("berlin.net.xml", "./tls.add.xml")

各文件:
    detectors.py  E1 / E1_internal / E2 / E3 探测器与空占位文件
    meandata.py   edgeData / laneData 宏观统计输出
    tls.py        信号灯状态 / 相位方案 / 切换记录 timedEvent 输出
LastEditTime: 2026-12-11
"""

from tshub.scenario.detectors.meandata import write_meandata
from tshub.scenario.detectors.placement import DEFAULT_DETECTORS, write_detectors, write_empty_additional
from tshub.scenario.detectors.tls import TLS_EVENT_TYPES, write_tls_outputs

__all__ = [
    "DEFAULT_DETECTORS",
    "TLS_EVENT_TYPES",
    "write_detectors",
    "write_empty_additional",
    "write_meandata",
    "write_tls_outputs",
]
