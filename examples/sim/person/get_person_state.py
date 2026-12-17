"""
获得行人的状态 obs['person']
"""

from pathlib import Path

from tshub import Scenario, TSHub

scenario = Scenario.load(
    Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/pedestrians.tshub.yaml"
)


def main():
    with TSHub(scenario, end_time=120) as pedestrians:
        obs, info = pedestrians.reset(seed=42)
        while not info["done"]:
            obs, info = pedestrians.step()
            if info["step"] % 10 == 0:
                for name, state in list(obs["person"].items())[:3]:
                    print(
                        f"t={info['time']:g}s  {name} 步速={state['speed']:.2f}m/s  等待={state['waiting_time']:g}s"
                    )


if __name__ == "__main__":
    main()
