"""创建一位行人，改变步行速度，再将控制权交还给仿真器。"""

from pathlib import Path

from tshub import PersonConfig, PersonSpawn, Release, TSHub


def main():
    walker = PersonSpawn(edges=["gsndj_n7", "gsndj_s5"])
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        person=PersonConfig(spawn={"walker": walker}),
        end_time=12,
    ) as walking:
        obs, info = walking.reset(seed=42)
        while not info["done"]:
            # 行人在出发后才会出现在 ready 中。速度指令会持续生效。
            actions = {}
            if "walker" in info["ready"]["person"]:
                command = {"speed": 0.8} if info["time"] < 6 else Release()
                actions["person"] = {"walker": command}
            obs, info = walking.step(actions)
            if "walker" in obs["person"]:
                state = obs["person"]["walker"]
                print(
                    f"t={info['time']:g}s  步速={state['speed']:.2f}m/s  指定速度={state['speed_override']}"
                )


if __name__ == "__main__":
    main()
