"""
飞行器的离散动作, action = Compass(speed, heading_index)
+ stationary: 保持不动
+ horizontal_movement: 高度不变, 8 个水平方向 (heading_index ∈ [0, 8))
+ vertical_movement: 0 不动 / 1 向上 / 2 向下
+ combined_movement: 8 个方位角 × 5 个俯仰角 (heading_index ∈ [0, 40))
Compass(speed, heading_index) 映射为世界坐标系的目标速度,
机头朝向速度方向, 由多旋翼动力学执行 (有惯性, 不会瞬间转向); 一直执行到下一个动作.
"""

import random
from pathlib import Path

from tshub import AircraftConfig, TSHub
from tshub.sim.aircraft import Compass, directions
from tshub.sim.utils.log import dict_to_str

ACTION_TYPE = (
    "horizontal_movement"  # stationary / horizontal_movement / vertical_movement / combined_movement
)


def main():
    rng = random.Random(42)
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=120,
        aircraft={
            "a1": AircraftConfig(position=(1700, 1050, 100), action_type=ACTION_TYPE),
            "a2": AircraftConfig(position=(1880, 830, 100), action_type=ACTION_TYPE),
        },
    ) as flight_control:
        obs, info = flight_control.reset(seed=42)
        while not info["done"]:
            actions = {
                aircraft_id: Compass(5, rng.randrange(len(directions(ACTION_TYPE))))
                for aircraft_id in info["ready"]["aircraft"]
            }
            obs, info = flight_control.step({"aircraft": actions})
            print(f"SIM: {info['time']}\n{dict_to_str(obs['aircraft'])}")


if __name__ == "__main__":
    main()
