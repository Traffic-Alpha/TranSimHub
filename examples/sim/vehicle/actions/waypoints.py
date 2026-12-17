"""
用 Waypoints 控制混合交通中的一辆 CAV (其余背景车由 SUMO 控制)
+ Spawn 在 single_junction 中加入一辆不在 route 文件中的 CAV, 路径为 gsndj_s4 -> 161701303#10 (左转);
+ 一个简单的规划器: 沿 obs 中的 reference_path (车道中心线) 生成未来 3 s 的 waypoints,
  速度受前车与红灯限制 (见 plan_speed), 每 0.5 s 重新规划一次;
+ 左转进入 161701303#10 之后 Release, 交还给 SUMO;
+ 再 Spawn 一辆不受控的 hdv 跟在后面 (由 SUMO 控制), 它的 leader 是 cav.
背景车可以看到这辆 CAV (moveToXY 的 keepRoute=2 会把车匹配到车道上), 会在它后面跟驰.
运行: python waypoints.py --tracker bicycle  (或 ideal)
"""

import argparse
import math
from pathlib import Path

from tshub import Release, Spawn, SumoConfig, TSHub, VehicleConfig
from tshub.sim.utils.trajectory import cumulative_length, point_at_distance
from tshub.sim.vehicle import Waypoints

HERE = Path(__file__).resolve().parent

CRUISE_SPEED = 10.0  # 期望速度 (m/s)
COMFORT_DECEL = 2.5  # 规划时使用的减速度 b (m/s^2)
STOP_MARGIN = 3.0  # 停车时与前车 / 停止线保持的距离 (m)
HORIZON, DT = 3.0, 0.5  # 规划 3 s, 每 0.5 s 一个点
REPLAN_INTERVAL = 0.5  # 每 0.5 s 重新规划一次 (中间继续跟踪上一次的轨迹)


def stop_distance(cav) -> float:
    """前方需要停下来的距离 (m), 没有障碍时为 inf

    + 前车: leader = (id, gap), gap 是自车车头到前车车尾的距离再减去自车的 minGap (SUMO 默认 2.5 m);
    + 信号灯: next_tls = [(tls_id, link_index, distance, state)], distance 是车头到停止线的距离,
      红灯 (r/R) 一定停; 黄灯 (y/Y) 只有在能停下来时才停 (d > v^2 / (2b), 匀减速的刹车距离).
    """
    d = math.inf
    if cav["leader"] is not None:
        d = min(d, cav["leader"][1])
    v = cav["speed"]
    for _, _, distance, state in cav["next_tls"][:1]:  # 只看最近的一个信号灯
        if state in "rR" or (state in "yY" and distance > v * v / (2 * COMFORT_DECEL)):
            d = min(d, distance)
    return max(0.0, d - STOP_MARGIN)


def plan(cav):
    """沿 reference_path 生成 waypoints

    速度曲线: v_k = min(v_cruise, v_{k-1} + a*dt, sqrt(2 b d_k)), 其中 d_k 为第 k 个点到停车点的剩余距离.
    sqrt(2 b d) 来自匀减速运动 v^2 = 2 b d, 保证以减速度 b 能在停车点之前停下;
    v_{k-1} + a*dt 限制加速度 (a = 1.5 m/s^2), 避免从静止时直接要求很大的速度.
    """
    path = cav["reference_path"]  # 第一个点就是当前车头位置
    if len(path) < 2:
        return None
    cum_s = cumulative_length(path)
    stop_at = min(stop_distance(cav), cum_s[-1])  # 不要超过参考线的长度
    points, s, v = [], 0.0, cav["speed"]
    for _ in range(int(HORIZON / DT)):
        v = min(CRUISE_SPEED, v + 1.5 * DT, math.sqrt(2 * COMFORT_DECEL * max(0.0, stop_at - s)))
        s = min(stop_at, s + v * DT)
        points.append(point_at_distance(path, cum_s, s)[0])
    return Waypoints(points, dt=DT)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--tracker", default="bicycle", choices=["bicycle", "ideal"])
    parser.add_argument("--gui", action="store_true")
    args = parser.parse_args()

    scene_file = HERE.parents[2] / "sample_scenes/single_junction/scene.tshub.yaml"
    with TSHub(
        scene_file,
        step_length=0.1,
        end_time=120,
        sumo=SumoConfig(gui=args.gui),
        vehicle=VehicleConfig(
            controlled_vtypes=(),  # route 文件中的车都是背景车, 只控制下面 spawn 的 cav
            tracker=args.tracker,
            spawn={
                "cav": Spawn(route=["gsndj_s4", "161701303#10"], depart=5.0, depart_speed=str(CRUISE_SPEED)),
                # 跟在 cav 后面的人类驾驶车辆 (controlled=False, 由 SUMO 的跟驰模型控制), 用来观察背景车对 cav 的反应
                "hdv": Spawn(
                    route=["gsndj_s4", "161701303#10"],
                    depart=8.0,
                    depart_speed=str(CRUISE_SPEED),
                    controlled=False,
                ),
            },
            reference_path_length=60.0,  # 3 s * 10 m/s = 30 m, 留一些余量
        ),
    ) as vehicle_control:
        obs, info = vehicle_control.reset(seed=42)
        last_plan, released, done = -math.inf, False, False
        while not info["done"]:
            actions = {}
            cav = obs["vehicle"].get("cav")
            if cav is not None and "cav" in info["ready"]["vehicle"]:
                if cav["road_id"] == "161701303#10" and cav["lane_position"] > 20:  # 已经完成左转
                    actions["cav"] = Release()
                    print(f"SIM: t={info['time']:.1f} 完成左转, 交还给 SUMO")
                elif info["time"] - last_plan >= REPLAN_INTERVAL - 1e-6:
                    command = plan(cav)
                    if command is not None:
                        actions["cav"] = command
                        last_plan = info["time"]
                progress = cav["plan_progress"]
                if progress and abs(info["time"] % 2.0) < 1e-6:  # 每 2 s 打印一次跟踪情况
                    print(
                        f"SIM: t={info['time']:.1f} road={cav['road_id']} v={cav['speed']:.1f} "
                        f"hdv.leader={obs['vehicle'].get('hdv', {}).get('leader')} status={progress['status']} "
                        f"error={progress['tracking_error']:.2f} m (lateral {progress['lateral_error']:.2f} m)"
                    )
            obs, info = vehicle_control.step({"vehicle": actions} if actions else None)
            if obs["vehicle"].get("cav", {}).get("collided"):
                print(f"SIM: t={info['time']:.1f} cav 发生碰撞")
