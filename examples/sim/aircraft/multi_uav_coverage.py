"""
多无人机协同覆盖: 每架无人机负责一部分车辆, 飞到这些车辆的中心上空
+ 每 5 s 决策一次: 统计每架无人机相机覆盖的车辆 (XY 平面上距离 <= cover_radius);
+ 简单的分配: 按 x 坐标把车辆排序后平均分成 N 组, 第 i 架无人机飞向第 i 组的中心 (Waypoints, 一个点);
+ 打印覆盖的车辆数与累计能耗. 实际的协同算法 (任务分配 / 强化学习) 替换 assign 即可.
"""

import math
from pathlib import Path

from tshub import AircraftConfig, TSHub
from tshub.sim.aircraft import Waypoints

ALTITUDE, DECISION_INTERVAL = 60.0, 5.0
UAVS = ["u0", "u1", "u2"]


def covered_vehicles(obs, uav):
    """无人机相机拍到的车辆: 在 XY 平面上计算距离 (正下方的车辆三维距离等于飞行高度, 不能用三维距离)"""
    x, y, _ = obs["aircraft"][uav]["position"]
    radius = obs["aircraft"][uav]["cover_radius"]
    return [v_id for v_id, v in obs["vehicle"].items() if math.dist(v["position"], (x, y)) <= radius]


def assign(vehicles, n):
    """按 x 坐标把车辆分成 n 组, 返回每组的中心 (没有车时为 None)"""
    positions = sorted(v["position"] for v in vehicles.values())
    size = max(1, -(-len(positions) // n))  # 向上取整
    groups = [positions[i * size : (i + 1) * size] for i in range(n)]
    return [None if not g else (sum(p[0] for p in g) / len(g), sum(p[1] for p in g) / len(g)) for g in groups]


def main():
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=120,
        aircraft={u: AircraftConfig(position=(1600 + 100 * i, 1000, ALTITUDE)) for i, u in enumerate(UAVS)},
    ) as flight_control:
        obs, info = flight_control.reset(seed=42)
        last_decision = -DECISION_INTERVAL
        while not info["done"]:
            actions = {}
            if info["time"] - last_decision >= DECISION_INTERVAL - 1e-6 and obs["vehicle"]:
                last_decision = info["time"]
                for uav, center in zip(UAVS, assign(obs["vehicle"], len(UAVS))):
                    if center is not None:  # 新的目标替换旧的 (还没到达也可以替换)
                        actions[uav] = Waypoints([(*center, ALTITUDE)], speed=10.0, acceptance_radius=2.0)
                print(
                    f"SIM: t={info['time']:.0f} "
                    + ", ".join(
                        f"{u}: {len(covered_vehicles(obs, u))} vehicles, {obs['aircraft'][u]['energy_used'] / 1000:.1f} kJ"
                        for u in UAVS
                    )
                )
            obs, info = flight_control.step({"aircraft": actions} if actions else None)


if __name__ == "__main__":
    main()
