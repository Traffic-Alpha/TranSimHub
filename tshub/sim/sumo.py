"""
@Author: WANG Maonan
@Date: 2026-11-05
@Description: 管理一个 SUMO 进程: 生成命令行, 启动/关闭, 多次 reset 时另存上一轮的输出文件
LastEditTime: 2026-11-25
"""

import importlib
import itertools
import logging
import os
import shutil
from pathlib import Path

import sumolib

from tshub.scenario import Scenario
from tshub.sim.config import SumoConfig
from tshub.sim.settings import SimulationSettings

logger = logging.getLogger(__name__)


class SumoProcess:
    _labels = itertools.count(1)  # traci 多连接时, 每个环境使用不同的 label

    def __init__(self, scene: Scenario, config: SumoConfig, settings: SimulationSettings) -> None:
        self.scene = scene
        self.settings = settings
        self.config = config
        self.label = f"tshub_{next(SumoProcess._labels)}"
        self.traci = importlib.import_module("libsumo" if config.libsumo else "traci")
        self.connection = None  # 运行中的 traci connection (libsumo 时为模块本身)
        self.run_count = 0  # 已经启动的次数

    @property
    def running(self) -> bool:
        return self.connection is not None

    def build_cmd(self, seed: int, event_route: Path | None = None) -> list[str]:
        """生成 SUMO 命令行, seed 为这一轮的随机数种子"""
        c = self.config
        cmd = [
            sumolib.checkBinary("sumo-gui" if c.gui else "sumo"),
            "-c",
            str(self.scene.config),
            "--no-step-log",
            "true",
            "--no-warnings",
            str(not c.warnings).lower(),
            "--max-depart-delay",
            str(c.max_depart_delay),
            "--waiting-time-memory",
            str(c.waiting_time_memory),
            "--time-to-teleport",
            str(c.time_to_teleport),
        ]
        if event_route is not None:
            cmd += ["-r", ",".join(map(str, (event_route, *self.scene.routes)))]
        timing = self.settings
        if timing.begin_time is not None:
            cmd += ["-b", str(timing.begin_time)]
        cmd += ["-e", str(timing.end_time), "--seed", str(seed)]
        if timing.step_length is not None:
            cmd += ["--step-length", str(timing.step_length)]
        if c.lanechange_duration is not None:
            cmd += ["--lanechange.duration", str(c.lanechange_duration)]
        if c.check_junction_collisions:
            cmd += ["--collision.check-junctions", "true"]
        if c.num_clients > 1:
            cmd += ["--num-clients", str(c.num_clients)]
        if c.gui:  # 直接开始仿真, 结束后关闭窗口
            cmd += ["--start", "--quit-on-end"]
        if c.collision_action is not None:
            cmd += ["--collision.action", c.collision_action]

        o = c.outputs
        if o.tripinfo is not None:
            # 给所有车辆装上 emissions device, tripinfo 中才会有排放 / 油耗
            cmd += ["--device.emissions.probability", "1.0", "--tripinfo-output", o.tripinfo]
            if o.tripinfo_unfinished:
                cmd.append("--tripinfo-output.write-unfinished")
        for option, path in (
            ("--collision-output", o.collisions),
            ("--statistic-output", o.statistic),
            ("--summary", o.summary),
            ("--queue-output", o.queue),
            ("--fcd-output", o.fcd),
        ):
            if path is not None:
                cmd += [option, path]
        if o.additional_files:
            # -a 会替换整个列表，保留交通方案中的检测器并按路径去重。
            files = dict.fromkeys(self.scene.additional_files)
            for name in o.additional_files:
                files[Path(name).resolve()] = None
            cmd += ["-a", ",".join(map(str, files))]
        return cmd

    def _rotate_outputs(self) -> None:
        """把上一轮的输出另存为 xxx_{n}.xml, 防止被这一轮覆盖"""
        for path in self.config.outputs.rotated_files():
            if os.path.exists(path):
                stem, ext = os.path.splitext(path)
                shutil.copy(path, f"{stem}_{self.run_count}{ext}")

    def start(self, seed: int, event_route: Path | None = None):
        """启动 SUMO, 返回 connection"""
        if self.running:
            self.close()
        if self.run_count > 0:
            self._rotate_outputs()
        for path in self.config.outputs.rotated_files():  # SUMO 不会创建输出文件夹
            folder = os.path.dirname(os.path.abspath(path))
            os.makedirs(folder, exist_ok=True)
        cmd = self.build_cmd(seed, event_route)
        logger.debug(f"SIM: {' '.join(cmd)}")
        if self.config.libsumo:
            # libsumo 在当前进程中运行 SUMO, 没有 socket 通信, 速度更快; 但一个进程只能有一个仿真,
            # 也不支持 sumo-gui
            self.traci.start(cmd)
            self.connection = self.traci
        else:
            port = {} if self.config.remote_port is None else {"port": self.config.remote_port}
            self.traci.start(cmd, label=self.label, **port)
            # 用 label 区分不同的连接, 同一进程中可以同时运行多个环境
            self.connection = self.traci.getConnection(self.label)
            if self.config.num_clients > 1:
                # 多个客户端连接同一个 SUMO 时, order 决定每一步中各客户端执行命令的顺序
                self.connection.setOrder(1)
        self.run_count += 1
        logger.info(f"SIM: Start {self.label} (run {self.run_count}).")
        return self.connection

    def close(self) -> None:
        if not self.running:
            return
        try:
            if self.config.libsumo:
                self.traci.close()
            else:
                self.connection.close()
        finally:
            self.connection = None
            logger.info(f"SIM: Close {self.label}.")
