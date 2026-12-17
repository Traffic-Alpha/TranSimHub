"""
速度指令 Velocity, 对比 multirotor 与 kinematic 两种动力学
+ 前 10 s: 世界坐标系向东 10 m/s, 机头保持朝北 (多旋翼可以侧飞, 偏航与飞行方向独立);
+ 之后 10 s: 机体坐标系向前 5 m/s, 同时以 0.3 rad/s 转向 (绕圈);
+ 最后: Hold() 悬停.
multirotor 的速度需要约 2 s 才能达到 90%, 加速时机身倾斜 (pitch / roll); kinematic 的速度瞬间到达, 姿态始终为 0.
"""

import math
from pathlib import Path

from tshub import AircraftConfig, TSHub
from tshub.sim.aircraft import Hold, Velocity


def main():
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=30,
        aircraft={
            "multirotor": AircraftConfig(position=(1700, 1000, 60), yaw=math.pi / 2),
            "kinematic": AircraftConfig(position=(1700, 900, 60), yaw=math.pi / 2, dynamics="kinematic"),
        },
    ) as flight_control:
        obs, info = flight_control.reset(seed=42)
        while not info["done"]:
            t = info["time"]
            if t < 10:
                command = Velocity(10, 0, 0)  # 世界坐标系, 没有给出 yaw 时保持当前偏航 (朝北)
            elif t < 20:
                command = Velocity(5, 0, 0, frame="body", yaw_rate=0.3)
            else:
                command = Hold()
            obs, info = flight_control.step({"aircraft": {a: command for a in info["ready"]["aircraft"]}})
            for aircraft_id, s in obs["aircraft"].items():
                print(
                    f"SIM: t={info['time']:.0f} {aircraft_id:10s} v=({s['velocity'][0]:5.2f}, {s['velocity'][1]:5.2f}) "
                    f"yaw={math.degrees(s['yaw']):6.1f} pitch={math.degrees(s['pitch']):5.1f} roll={math.degrees(s['roll']):5.1f} "
                    f"power={s['power']:.0f} W"
                )


if __name__ == "__main__":
    main()
