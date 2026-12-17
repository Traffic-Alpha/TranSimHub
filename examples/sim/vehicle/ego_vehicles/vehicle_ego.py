"""
只控制受控车辆 (vType 在 VehicleConfig.controlled_vtypes 中, 默认 ('ego',)), 其余车辆由 SUMO 控制
受控车辆关闭了 SUMO 的速度/变道安全检查, 出现在 info['ready']['vehicle'] 中.
"""

import random
from pathlib import Path

from tshub import TSHub, VehicleConfig


def main():
    rng = random.Random(42)
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=300,
        vehicle=VehicleConfig(action_type="lane"),
    ) as vehicle_control:
        obs, info = vehicle_control.reset(seed=42)
        while not info["done"]:
            actions = {veh_id: {"lane_change": rng.randint(0, 3)} for veh_id in info["ready"]["vehicle"]}
            if actions and info["step"] % 5 == 0:
                print(f"t={info['time']:g}s  受控车辆动作={actions}")
            obs, info = vehicle_control.step({"vehicle": actions})


if __name__ == "__main__":
    main()
