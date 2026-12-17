"""读取车辆 ID、当前车道和车速。"""

from pathlib import Path

from tshub import TSHub


def main():
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=60,
    ) as monitoring:
        obs, info = monitoring.reset(seed=42)
        while not info["done"]:
            obs, info = monitoring.step()
            if info["step"] % 10 == 0:
                # obs 包含当前在路网中的所有车辆。车辆驶入和驶出时，ID 集合会改变。
                vehicles = obs["vehicle"]
                print(f"t={info['time']:g}s  车辆总数={len(vehicles)}")
                for name, state in list(vehicles.items())[:3]:
                    print(f"  {name}  车道={state['lane_id']}  车速={state['speed']:.2f}m/s")


if __name__ == "__main__":
    main()
