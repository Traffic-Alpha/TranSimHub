"""
@Author: WANG Maonan
@Date: 2026-11-05
@Description: TSHub 的配置
+ SumoConfig: SUMO 进程的启动参数 (所有时间都是秒);
+ 每个模块的默认设置来自任务 YAML。TSHub 的显式参数可以覆盖或关闭对应模块。
单位: 时间为秒, 距离为 m, 速度为 m/s, 角度为弧度; 必须用度的参数在名字中带 _deg (例如 camera_fov_deg).
LastEditTime: 2026-11-25
"""

import math
import os
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Any

from tshub.sim.v2x.config import V2XConfig as V2XConfig

DEFAULT_END_TIME = 3600
COLLISION_ACTIONS = ("teleport", "warn", "none", "remove")


@dataclass
class SumoOutputs:
    """SUMO 的输出文件, None 表示不输出. 多次 reset 时, 上一轮的文件会复制为 xxx_{n}.xml 保存"""

    tripinfo: str | None = None  # --tripinfo-output (同时开启 emission device)
    collisions: str | None = None
    statistic: str | None = None  # --statistic-output, 整个仿真的统计
    summary: str | None = None  # --summary, 每一步的汇总
    queue: str | None = None  # --queue-output, 每一步每条车道的排队
    fcd: str | None = None  # --fcd-output, 车辆轨迹
    additional_files: list[str] | None = (
        None  # -a, 例如探测器/信号灯输出的 add 文件 (xxx.add.xml 对应输出 xxx.out.xml)
    )
    tripinfo_unfinished: bool = True  # 没有到达终点的车辆也写入 tripinfo

    def __post_init__(self) -> None:
        if isinstance(self.additional_files, str):
            raise TypeError("SumoOutputs.additional_files 需要是文件路径列表, 例如 ['det.add.xml'].")

    def rotated_files(self) -> list[str]:
        """需要在 reset 前另存的输出文件"""
        files = [
            f
            for f in (self.tripinfo, self.statistic, self.summary, self.queue, self.fcd, self.collisions)
            if f is not None
        ]
        for path in self.additional_files or ():
            folder, name = os.path.split(path)
            if ".add" in name:
                files.append(os.path.join(folder, ".out".join(name.rsplit(".add", 1))))
        return files


@dataclass(kw_only=True)
class SumoConfig:
    """SUMO 仿真的启动参数"""

    gui: bool = False  # 使用 sumo-gui
    libsumo: bool = False  # 使用 libsumo (更快, 但一个进程只能有一个仿真)
    max_depart_delay: float = 100000  # 车辆无法进入路网超过该时间 (秒) 则丢弃
    time_to_teleport: float = -1  # 车辆卡住多久后瞬移, -1 表示不瞬移
    waiting_time_memory: float = 10000  # 累积等待时间的记忆长度 (秒)
    collision_action: str | None = None  # 碰撞之后的处理, 见 https://sumo.dlr.de/docs/Simulation/Safety.html
    remote_port: int | None = None  # 指定 traci 端口 (libsumo 不需要)
    num_clients: int = 1  # 多个 traci client 同时连接
    warnings: bool = False  # 是否输出 SUMO 的警告 (默认关闭: 大路网的警告很多, 例如车辆瞬移, 刷屏)
    # 横向连续换道耗时（秒）。0 表示瞬时换道，None 沿用 sumocfg。
    lanechange_duration: float | None = 3.0
    check_junction_collisions: bool = False
    outputs: SumoOutputs = field(default_factory=SumoOutputs)

    def __post_init__(self) -> None:
        if self.lanechange_duration is not None and (
            not math.isfinite(self.lanechange_duration) or self.lanechange_duration < 0
        ):
            raise ValueError("lanechange_duration must be nonnegative and finite")
        if self.collision_action is not None and self.collision_action not in COLLISION_ACTIONS:
            raise ValueError(
                f"collision_action 只可以是 {COLLISION_ACTIONS}, 现在是 {self.collision_action}."
            )
        if self.num_clients < 1:
            raise ValueError(f"num_clients 需要大于等于 1, 现在是 {self.num_clients}.")
        if self.libsumo:
            if self.gui:
                raise ValueError("libsumo=True 不能与 gui=True 同时使用.")
            if self.num_clients > 1:
                raise ValueError("libsumo=True 不支持多客户端 (num_clients > 1).")
            if self.remote_port is not None:
                raise ValueError("libsumo=True 不支持指定 remote_port.")


@dataclass
class Spawn:
    """在 reset 时加入一辆 route 文件中没有的车辆 (例如混合交通中的 CAV)

    Args:
        route: 车辆经过的 edge, 例如 ['E0', 'E1'].
        vtype: vType id, 需要在 route 文件中定义 (或使用 SUMO 自带的 'DEFAULT_VEHTYPE').
        depart: 出发时间 (秒); 不晚于仿真开始时间时立即出发.
        depart_lane / depart_pos / depart_speed: 与 SUMO <vehicle> 的 departLane / departPos / departSpeed 相同,
            可以是数字或者 SUMO 的关键字 (例如 'best', 'random', 'max').
        controlled: 是否为受控车辆 (出现在 info['ready']['vehicle'] 中).
    """

    route: Sequence[str]
    vtype: str = "DEFAULT_VEHTYPE"
    depart: float = 0.0
    depart_lane: str = "best"
    depart_pos: str = "base"
    depart_speed: str = "0"
    controlled: bool = True

    def __post_init__(self) -> None:
        if isinstance(self.route, str):
            raise TypeError("Spawn.route 需要是 edge 列表, 例如 ['E0', 'E1'].")
        if len(self.route) == 0:
            raise ValueError("Spawn.route 至少需要一个 edge.")


@dataclass
class VehicleConfig:
    """车辆模块: 观测路网中所有车辆, 并控制受控车辆 (其余的背景车由 SUMO 控制)

    受控车辆 = controlled_ids 中的车辆 + vType 在 controlled_vtypes 中的车辆 + Spawn(controlled=True) 的车辆.
    受控车辆可以接受两类动作 (见 tshub.sim.vehicle):
        行为级: {'lane_change': 2} 等, 格式由 action_type 决定, 底层仍由 SUMO 执行;
        轨迹级: Waypoints([...]), 由 tracker 跟踪, 用 moveToXY 直接写入 SUMO; Release() 交还给 SUMO.
    """

    action_type: str = (
        "lane"  # 行为级动作: 'lane' / 'speed' / 'lane_continuous_speed', 见 tshub.sim.vehicle.actions
    )
    controlled_ids: Sequence[str] = ()  # 受控车辆的 id
    controlled_vtypes: Sequence[str] = ("ego",)  # vType 在这里的车辆是受控车辆 (精确匹配)
    spawn: dict[str, Spawn] | None = None  # {vehicle_id: Spawn}, reset 时加入的车辆
    tracker: str = "bicycle"  # Waypoints 的跟踪器: 'bicycle' (自行车模型 + Stanley) / 'ideal' (完美跟踪)
    tracker_params: dict[str, Any] = field(
        default_factory=dict
    )  # 见 tshub.sim.vehicle.actions.tracking.bicycle.BicycleParams
    reference_path_length: float = 50.0  # 受控车辆 obs 中 reference_path 的长度 (m), 0 表示不计算
    reference_path_spacing: float = 2.0  # reference_path 相邻两点的间隔 (m)
    highlight: bool = False  # sumo-gui 中高亮受控车辆

    def __post_init__(self) -> None:
        if isinstance(self.controlled_vtypes, str) or isinstance(self.controlled_ids, str):
            raise TypeError('controlled_ids / controlled_vtypes 需要是 list, 例如 controlled_vtypes=["ego"].')
        if self.reference_path_spacing <= 0:
            raise ValueError(f"reference_path_spacing 需要大于 0, 现在是 {self.reference_path_spacing}.")


@dataclass
class PersonSpawn:
    """在 reset 时加入一名 route 文件中没有的行人

    Args:
        edges: 步行经过的 edge, 第一个为出发的 edge, 最后一个为终点; 只给起终点时 SUMO 自动规划 (经过人行横道).
        ptype: 行人的 vType id (vClass pedestrian), 需要在 route 文件中定义 (或使用 SUMO 自带的 'DEFAULT_PEDTYPE').
        depart: 出发时间 (秒); 不晚于仿真开始时间时立即出发.
        depart_pos / arrival_pos: 在起点 / 终点 edge 上的位置 (m), arrival_pos 为 None 时走到 edge 末端.
        controlled: 是否为受控行人 (出现在 info['ready']['person'] 中).
    """

    edges: Sequence[str]
    ptype: str = "DEFAULT_PEDTYPE"
    depart: float = 0.0
    depart_pos: float = 0.0
    arrival_pos: float | None = None
    controlled: bool = True

    def __post_init__(self) -> None:
        if isinstance(self.edges, str):
            raise TypeError("PersonSpawn.edges 需要是 edge 列表, 例如 ['E0', 'E1'].")
        if len(self.edges) == 0:
            raise ValueError("PersonSpawn.edges 至少需要一个 edge.")


@dataclass
class PersonConfig:
    """行人模块: 观测路网中所有行人, 并控制受控行人 (其余由 SUMO 的行人模型控制)

    受控行人 = controlled_ids 中的行人 + vType 在 controlled_types 中的行人 + PersonSpawn(controlled=True) 的行人.
    受控行人的动作见 tshub.sim.person: 闯红灯 ignore_red、步行速度 speed、改走路线 walk, Release() 交还给 SUMO.
    """

    controlled_ids: Sequence[str] = ()  # 受控行人的 id
    controlled_types: Sequence[str] = ()  # vType 在这里的行人是受控行人 (精确匹配)
    spawn: dict[str, PersonSpawn] | None = None  # {person_id: PersonSpawn}, reset 时加入的行人
    highlight: bool = False  # sumo-gui 中高亮受控行人

    def __post_init__(self) -> None:
        if isinstance(self.controlled_types, str) or isinstance(self.controlled_ids, str):
            raise TypeError('controlled_ids / controlled_types 需要是 list, 例如 controlled_ids=["p0"].')


@dataclass
class TrafficLightConfig:
    """信号灯模块 (TSHub(traffic_light=True) 时控制路网中所有的信号灯)"""

    ids: list[str] | None = None  # 需要控制的信号灯, None 表示路网中所有的信号灯
    action_type: str = "next_or_not"  # 见 tshub.sim.traffic_light.actions
    decision_interval: float | None = 5  # 两次决策之间的时间 (秒); 时长类动作为 None 时每个相位/周期决策一次
    yellow_time: float = 3  # 黄灯时间 (秒)
    min_green: float = 5  # 最小绿灯时间 (秒), 时长类动作使用
    init_green: float = 20  # 初始绿灯时间 (秒), 时长类动作使用

    def __post_init__(self) -> None:
        if self.ids is None:
            return
        if isinstance(self.ids, str) or not self.ids:
            raise ValueError(
                f"TrafficLightConfig.ids 需要是非空的 list (或 None 表示所有信号灯), 现在是 {self.ids!r}."
            )
        self.ids = list(self.ids)


@dataclass
class AircraftConfig:
    """一架飞行器的初始化参数, 初始状态为在 position 悬停 (动作见 tshub.sim.aircraft.actions)"""

    position: tuple[float, float, float]  # 初始位置 (x, y, z), m
    yaw: float = 0.0  # 初始偏航角 (rad, +x 为 0, 逆时针为正)
    aircraft_type: str = "drone"
    action_type: str = (
        "horizontal_movement"  # 离散动作 Compass 的方向表, 见 tshub.sim.aircraft.actions.compass
    )
    dynamics: str = "multirotor"  # 'multirotor' / 'kinematic', 见 tshub.sim.aircraft.dynamics
    dynamics_params: dict[str, Any] | None = None  # 见 MultirotorParams / KinematicParams
    energy_params: dict[str, Any] | None = None  # 见 EnergyParams
    # 阵风种子默认由回合种子和飞行器 ID 派生
    camera_fov_deg: float = 90.0  # 机载相机 (竖直向下) 的视场角 (度), 地面覆盖半径 = h * tan(FOV / 2)
    color: tuple[int, int, int] = (255, 0, 0)  # sumo-gui 中覆盖范围的颜色
    # 自定义地面覆盖半径 f(position, camera_fov_deg) -> radius (m), None 时使用 tshub.sim.aircraft.camera_cover_radius
    custom_update_cover_radius: Callable[[Sequence[float], float], float] | None = None

    def __post_init__(self) -> None:
        if len(self.position) != 3:
            raise ValueError(
                f"AircraftConfig.position 需要是长度为 3 的 (x, y, z), 现在长度为 {len(self.position)}."
            )
        if not all(math.isfinite(x) for x in (*self.position, self.yaw)):
            raise ValueError("Aircraft pose must be finite")
        if len(self.color) != 3:
            raise ValueError(
                f"AircraftConfig.color 需要是长度为 3 的 (r, g, b), 现在长度为 {len(self.color)}."
            )
        if not 0 < self.camera_fov_deg < 180:
            raise ValueError(
                f"AircraftConfig.camera_fov_deg 需要在 (0, 180) 度之间, 现在是 {self.camera_fov_deg}."
            )
