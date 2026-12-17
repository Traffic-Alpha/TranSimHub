"""
变道 + 连续速度 (action_type='lane_continuous_speed')
+ lane_change: -1 由 SUMO 决定 / 0 保持 / 1 向左 / 2 向右; target_speed: m/s, -1 由 SUMO 决定
"""

import random
from pathlib import Path

from tshub import TSHub, VehicleConfig


def main():
    rng = random.Random(42)
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=300,
        vehicle=VehicleConfig(action_type="lane_continuous_speed"),
    ) as vehicle_control:
        obs, info = vehicle_control.reset(seed=42)
        while not info["done"]:
            actions = {
                veh_id: {"lane_change": rng.randint(-1, 2), "target_speed": rng.uniform(5, 15)}
                for veh_id in info["ready"][
                    "vehicle"
                ]  # 受控车辆 (vType 在 VehicleConfig.controlled_vtypes 中, 默认 ('ego',))
            }
            if actions and info["step"] % 5 == 0:
                print(f"t={info['time']:g}s  受控车辆动作={actions}")
            obs, info = vehicle_control.step({"vehicle": actions})


if __name__ == "__main__":
    main()
