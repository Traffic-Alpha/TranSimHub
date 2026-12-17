"""
行人 + 车辆 + 信号灯
"""

from pathlib import Path

from tshub import Scenario, TrafficLightConfig, TSHub

scenario = Scenario.load(
    Path(__file__).resolve().parents[1] / "sample_scenes/single_junction/pedestrians.tshub.yaml"
)


def main():
    with TSHub(
        scenario,
        end_time=300,
        traffic_light=TrafficLightConfig(
            ids=["htddj_gsndj"], action_type="next_or_not", decision_interval=10
        ),
    ) as crossing:
        obs, info = crossing.reset(seed=42)
        while not info["done"]:
            obs, info = crossing.step({"traffic_light": {t: 1 for t in info["ready"]["traffic_light"]}})
            waiting = [p for p, s in obs["person"].items() if s["waiting_time"] > 0]
            print(
                f"SIM: {info['time']} {len(obs['person'])} persons ({len(waiting)} waiting), "
                f"{len(obs['vehicle'])} vehicles"
            )  # 行人的等待时间


if __name__ == "__main__":
    main()
