"""指定飞行轨迹上每个点的到达时间，观察飞行器跟踪轨迹的过程。"""

from pathlib import Path

from tshub import AircraftConfig, TSHub
from tshub.sim.aircraft import Trajectory


def main():
    x, y = 1781.9, 932.6
    aircraft = {"observer": AircraftConfig(position=(x + 100, y, 30))}
    # 每个点为 (相对时间, x, y, z)。先用 10 秒爬升，再用 10 秒飞到路口上方。
    trajectory = Trajectory([(10, x + 100, y, 60), (20, x, y, 60)])
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        aircraft=aircraft,
        step_length=1,
        end_time=25,
    ) as tracking:
        tracking.reset(seed=42)
        obs, info = tracking.step({"aircraft": {"observer": trajectory}})
        while not info["done"]:
            if info["step"] % 5 == 0:
                state = obs["aircraft"]["observer"]
                print(f"t={info['time']:g}s  位置={state['position']}  状态={state['command_status']}")
            obs, info = tracking.step()


if __name__ == "__main__":
    main()
