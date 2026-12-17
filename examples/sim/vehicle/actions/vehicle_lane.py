"""
用离散的车道动作控制受控车辆, 每一步随机选一半 (action_type='lane')
+ 0 保持车道加速 / 1 保持车道减速 / 2 向左变道 / 3 向右变道
"""

import random
from pathlib import Path

from tshub import TSHub, VehicleConfig


def main():
    rng = random.Random(42)
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=300,
        vehicle=VehicleConfig(action_type="lane", highlight=True),
    ) as vehicle_control:
        obs, info = vehicle_control.reset(seed=42)
        while not info["done"]:
            # 只能控制受控车辆 (vType 为 ego); 每一步随机选一半受控车辆给出动作, 其余的保持上一次的动作
            vehicle_ids = info["ready"]["vehicle"]
            selected = rng.sample(vehicle_ids, k=len(vehicle_ids) // 2)
            actions = {veh_id: {"lane_change": rng.randint(0, 3)} for veh_id in selected}
            if actions and info["step"] % 5 == 0:
                print(f"t={info['time']:g}s  受控车辆动作={actions}")
            obs, info = vehicle_control.step({"vehicle": actions})


if __name__ == "__main__":
    main()
