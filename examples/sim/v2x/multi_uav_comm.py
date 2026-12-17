"""
通信受限的多无人机协同覆盖
+ 把车辆按 100 m 的网格统计, 每个网格的车辆数作为「价值」;
+ 每架无人机每 6 s 选择一个目标网格并飞过去 (Waypoints), 无人机轮流决策 (u0 在 t = 0, 6, 12 ... 秒,
  u1 晚 2 s, u2 晚 4 s), 决策后通过 UAV-UAV 链路广播自己选择的目标 (intent);
+ 选择目标时跳过最近 8 s 内收到的其他无人机已经选择的网格 (没有收到的就不知道), 避免几架无人机挤在同一个地方;
+ 对比: 没有通信 / 通信距离 1000 m / 通信距离 150 m, 统计平均覆盖的车辆数与覆盖过的不同车辆数.
  这个小场景中 150 m 与 1000 m 的效果接近: 只有几架无人机想去同一个地方 (彼此很近) 时 intent 才有用,
  而那时它们本来就在通信范围内; 路网更大, 无人机更分散时通信距离的影响会更明显.
"""

import math
from collections import Counter
from pathlib import Path

from tshub import AircraftConfig, TSHub, V2XConfig
from tshub.sim.aircraft import Waypoints
from tshub.sim.v2x import Message

UAVS = ["u0", "u1", "u2"]
ALTITUDE, CELL = 60.0, 100.0  # 飞行高度 (m), 网格大小 (m)
DECISION_PERIOD, CLAIM_TTL = 6.0, 8.0  # 每架无人机的决策周期, 收到的 intent 有效多久 (s)


def cells(vehicles) -> Counter:
    """每个网格 (cx, cy) 中的车辆数"""
    return Counter((int(v["position"][0] // CELL), int(v["position"][1] // CELL)) for v in vehicles.values())


def choose(uav, values: Counter, claimed) -> tuple:
    """选择价值最高的、没有被其他无人机选择的网格; 价值相同时选近的 (距离作为很小的惩罚)"""
    x, y = uav["position"][:2]

    def score(cell):
        cx, cy = (cell[0] + 0.5) * CELL, (cell[1] + 0.5) * CELL
        return values[cell] - 0.001 * math.hypot(cx - x, cy - y)

    candidates = [c for c in values if c not in claimed] or list(values)
    return max(candidates, key=score)


def run(name: str, communicate: bool, max_range: float = 1000.0) -> None:
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=240,
        aircraft={u: AircraftConfig(position=(1650 + 130 * i, 940, ALTITUDE)) for i, u in enumerate(UAVS)},
        v2x=V2XConfig(vehicles=(), rsu=None, max_range=max_range),  # 只有无人机之间通信
    ) as multi_uav_comm:
        obs, info = multi_uav_comm.reset(seed=2)
        claims = {u: {} for u in UAVS}  # 每架无人机收到的 intent: {其他无人机: (网格, 收到的时间)}
        covered_union, samples = set(), []
        while not info["done"]:
            now = info["time"]
            for uav in UAVS:  # 接收
                for msg in obs["v2x"].get(uav, []):
                    claims[uav][msg["src"]] = (tuple(msg["payload"]["cell"]), msg["received_time"])
            aircraft_actions, messages = {}, {}
            values = cells(obs["vehicle"])
            for i, uav in enumerate(UAVS):
                if values and abs((now - 2 * i) % DECISION_PERIOD) < 1e-6 and now >= 2 * i:  # 轮流决策
                    claimed = (
                        {cell for cell, t in claims[uav].values() if now - t <= CLAIM_TTL}
                        if communicate
                        else set()
                    )
                    cell = choose(obs["aircraft"][uav], values, claimed)
                    target = ((cell[0] + 0.5) * CELL, (cell[1] + 0.5) * CELL, ALTITUDE)
                    aircraft_actions[uav] = Waypoints([target], speed=12.0, acceptance_radius=3.0)
                    if communicate:  # 广播自己的选择 (几十字节的 intent)
                        messages[uav] = [
                            Message(uav, "aircraft", {"cell": cell, "time": now}, topic="intent")
                        ]
            actions = {}
            if aircraft_actions:
                actions["aircraft"] = aircraft_actions
            if messages:
                actions["v2x"] = messages
            obs, info = multi_uav_comm.step(actions or None)
            now_covered = {
                v_id
                for uav in UAVS
                for v_id, v in obs["vehicle"].items()  # 相机拍到的车辆 (XY 平面距离)
                if math.dist(v["position"], obs["aircraft"][uav]["position"][:2])
                <= obs["aircraft"][uav]["cover_radius"]
            }
            covered_union |= now_covered
            samples.append(len(now_covered))
        stats = multi_uav_comm.modules["v2x"].stats
    print(
        f"{name:24s} vehicles covered on average={sum(samples) / len(samples):5.1f}  "
        f"different vehicles covered={len(covered_union):4d}  intents delivered={stats['delivered']}"
    )


if __name__ == "__main__":
    run("no communication", communicate=False)
    run("v2x, range 1000 m", communicate=True)
    run("v2x, range 150 m", communicate=True, max_range=150.0)
