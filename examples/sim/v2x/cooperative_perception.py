"""
协同感知: 路口上空的无人机把看到的车辆发给 CAV
+ CAV 自己的传感器只能看到 50 m 以内的车; 无人机悬停在路口上空 60 m, 相机 (视场角 90°) 的覆盖半径 = h * tan(FOV / 2) = 60 m;
+ 无人机每 0.5 s 把感知结果单播给 CAV, 三种内容:
  1. 目标列表: 每辆车的 id / 位置 / 速度 (几百字节);
  2. 原始图像: 1280x720 RGB, 约 22 Mbit (CAV 收到后自己做检测);
  3. 压缩图像: 同样的图像按 JPEG 10 倍压缩估计大小;
+ 统计 CAV 在每一步额外知道的车辆数 (无人机看到而自己看不到的) 与信息的年龄 (现在 - 无人机采集的时间).
  图像很大时传输时间接近发送间隔, 消息在发送队列中排队, 信息越来越旧, 这就是协同感知中带宽与时效的权衡.
"""

import math
from pathlib import Path

import numpy as np

from tshub import AircraftConfig, Spawn, TSHub, V2XConfig, VehicleConfig
from tshub.sim.v2x import Message, image_size_bits

JUNCTION = (1781.9, 932.6)
ALTITUDE, FOV = 60.0, 90.0  # 无人机高度 (m), 相机视场角 (度)
CAV_SENSOR_RANGE = 50.0  # CAV 自己的感知距离 (m)
SEND_INTERVAL = 0.5  # 无人机发送的间隔 (s)
IMAGE = np.zeros((720, 1280, 3), np.uint8)  # 代替真实图像, 只用来计算大小


def uav_detections(obs, now):
    """无人机的感知结果: 覆盖半径以内的车辆 (假设检测完全正确)"""
    uav = obs["aircraft"]["uav"]
    return {
        "time": now,
        "objects": [
            {"id": v_id, "position": tuple(v["position"]), "speed": v["speed"]}
            for v_id, v in obs["vehicle"].items()
            if math.dist(v["position"], uav["position"][:2]) <= uav["cover_radius"]
        ],
    }


def run(name: str, content: str) -> None:
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        step_length=0.1,
        end_time=120,
        vehicle=VehicleConfig(
            controlled_vtypes=(),
            spawn={
                # 由 SUMO 驾驶的联网车辆 (controlled=False), 只用来接收消息
                "cav": Spawn(
                    route=["gsndj_s4", "161701303#10"], depart=5.0, depart_pos="400", controlled=False
                )
            },
        ),
        aircraft={"uav": AircraftConfig(position=(*JUNCTION, ALTITUDE), camera_fov_deg=FOV)},
        v2x=V2XConfig(vehicles=["cav"], rsu=None),
    ) as cooperative_perception:
        obs, info = cooperative_perception.reset(seed=3)
        known_extra, ages, last_send = [], [], -math.inf
        latest = None  # CAV 最近收到的感知结果
        while not info["done"]:
            now = info["time"]
            for msg in obs["v2x"].get("cav", []):
                latest = msg["payload"] if content == "objects" else msg["payload"]["detections"]
            cav = obs["vehicle"].get("cav")
            if cav is not None:
                own = {
                    v_id
                    for v_id, v in obs["vehicle"].items()
                    if v_id != "cav" and math.dist(v["position"], cav["position"]) <= CAV_SENSOR_RANGE
                }
                if latest is not None:
                    extra = {o["id"] for o in latest["objects"]} - own - {"cav"}
                    known_extra.append(len(extra))
                    ages.append(now - latest["time"])
                else:
                    known_extra.append(0)
            messages = []
            if cav is not None and now - last_send >= SEND_INTERVAL - 1e-6:
                last_send = now
                detections = uav_detections(obs, now)
                if content == "objects":
                    messages.append(
                        Message("uav", "cav", detections, topic="objects")
                    )  # 大小由 JSON 长度估计
                else:  # 图像: CAV 收到后自己检测, 这里直接附上检测结果, 大小按图像计算
                    size = (
                        IMAGE.nbytes * 8
                        if content == "raw image"
                        else image_size_bits(720, 1280, compression=10)
                    )
                    messages.append(
                        Message("uav", "cav", {"detections": detections}, size_bits=size, topic="image")
                    )
            obs, info = cooperative_perception.step({"v2x": {"uav": messages}} if messages else None)
            if cav is not None and "cav" not in obs["vehicle"]:
                break
        stats = cooperative_perception.modules["v2x"].stats
    print(
        f"{name:22s} extra vehicles known={np.mean(known_extra):5.2f}  info age mean={np.mean(ages) if ages else math.nan:5.2f} s "
        f"max={max(ages) if ages else math.nan:5.2f} s  delivered={stats['delivered']}/{stats['sent']}  "
        f"data={stats['bits_sent'] / 8e6:7.1f} MB"
    )


if __name__ == "__main__":
    run("object list", "objects")
    run("raw image", "raw image")
    run("JPEG image (10x)", "jpeg image")
