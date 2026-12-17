"""
车道级的交通状态 obs['lane'], 能看到左转道排队、直行道畅通这类差异
"""

from pathlib import Path

from tshub import TSHub

HERE = Path(__file__).resolve().parent

scene_file = HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml"


def main():
    with TSHub(scene_file, end_time=1000, lane=True) as lane_monitor:
        obs, info = lane_monitor.reset(seed=42)
        while not info["done"]:
            obs, info = lane_monitor.step()
            if info["step"] % 100 == 0:  # 每 100 步看一次最堵的 5 个车道
                most_congested = sorted(obs["lane"].items(), key=lambda kv: kv[1]["speed_relative"])[:5]
                print(f"SIM: === Time {info['time']}, 最堵的 5 个车道 ===")
                for road_id, state in most_congested:
                    print(
                        f"SIM: {road_id:20s} 拥堵指数={state['speed_relative']:.2f} "
                        f"车辆数={state['vehicle_count']:3d} 停车数={state['halting_number']:3d} "
                        f"占有率={state['occupancy']:.2f}"
                    )


if __name__ == "__main__":
    main()
