"""
视觉语言导航 (VLN) 风格的宏动作
参考 AerialVLN / OpenFly 的离散动作: 前进 Forward(m), 转向 Turn(弧度), 上升 Ascend(m), 下降 Descend(m), 停止 Stop().
每个宏动作需要多个仿真步才能完成, 用 flight_control.step_until_ready 执行一个动作并等到它完成 (状态变为 'reached'),
相当于 VLN 中的「一步」. 实际使用时动作来自策略 (例如根据相机图像和指令选择), 这里用固定的动作序列.
"""

import math
from pathlib import Path

from tshub import AircraftConfig, TSHub
from tshub.sim.aircraft import Ascend, Descend, Forward, Stop, Turn

# 「上升 10 米, 向前 20 米, 左转, 再前进 10 米, 下降 5 米后停下」
PLAN = [Ascend(10), Forward(20), Turn(math.radians(90)), Forward(10), Descend(5), Stop()]


def main():
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=600,
        aircraft={"uav": AircraftConfig(position=(1781.9, 932.6, 30), yaw=0.0)},
    ) as flight_control:
        obs, info = flight_control.reset(seed=42)
        for command in PLAN:
            start = info["time"]
            obs, info = flight_control.step_until_ready({"aircraft": {"uav": command}})
            s = obs["aircraft"]["uav"]
            print(
                f"SIM: {command} -> {s['command_status']} in {info['time'] - start:.0f} s, "
                f"pos=({s['position'][0]:.1f}, {s['position'][1]:.1f}, {s['position'][2]:.1f}) yaw={math.degrees(s['yaw']):.0f}°, "
                f"energy={s['energy_used'] / 1000:.1f} kJ"
            )
            if info["done"]:
                break


if __name__ == "__main__":
    main()
