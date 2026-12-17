"""按顺序飞过四个航点。提交一次路径后持续步进，直到飞行器完成指令。"""

from pathlib import Path

from tshub import AircraftConfig, TSHub
from tshub.sim.aircraft import Waypoints


def main():
    x, y = 1781.9, 932.6
    aircraft = {"observer": AircraftConfig(position=(x - 60, y - 60, 50))}
    route = Waypoints(
        [(x + 60, y - 60, 50), (x + 60, y + 60, 60), (x - 60, y + 60, 60), (x - 60, y - 60, 50)],
        speed=8.0,
        acceptance_radius=3.0,
    )
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        aircraft=aircraft,
        end_time=80,
    ) as flight:
        flight.reset(seed=42)
        obs, info = flight.step({"aircraft": {"observer": route}})
        while True:
            state = obs["aircraft"]["observer"]
            print(f"t={info['time']:g}s  位置={state['position']}  状态={state['command_status']}")
            if state["command_status"] == "reached" or info["done"]:
                break
            # 飞行中不重复发送航点，以免重新开始这条路径。
            obs, info = flight.step()


if __name__ == "__main__":
    main()
