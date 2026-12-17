"""
只控制车辆的速度, 变道由 SUMO 决定 (action_type='speed')
+ speed_action: 0 加速 / 1 减速 / 2 保持; acceleration_rate: 加速度 (m/s^2), 一步的速度变化 = 加速度 × 步长
"""

from pathlib import Path

from tshub import TSHub, VehicleConfig


def main():
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=300,
        vehicle=VehicleConfig(action_type="speed"),
    ) as vehicle_control:
        obs, info = vehicle_control.reset(seed=42)
        while not info["done"]:
            actions = {
                veh_id: {"speed_action": 1, "acceleration_rate": 2} for veh_id in info["ready"]["vehicle"]
            }  # 只能控制受控车辆 (vType 为 ego)
            if actions and info["step"] % 5 == 0:
                print(f"t={info['time']:g}s  受控车辆动作={actions}")
            obs, info = vehicle_control.step({"vehicle": actions})


if __name__ == "__main__":
    main()
