"""
获得飞行器的状态 obs['aircraft'] (cover_radius 为相机在地面上的覆盖半径)
"""

from pathlib import Path

from tshub import AircraftConfig, TSHub


def main():
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=60,
        aircraft={
            "a1": AircraftConfig(position=(1700, 1000, 50)),
            "a2": AircraftConfig(
                position=(1600, 1100, 80), yaw=0.785, camera_fov_deg=60
            ),  # 机头朝东北, 窄视场角的相机
        },
    ) as flight_control:
        obs, info = flight_control.reset(seed=42)
        # 两架飞行器都悬停，比较不同高度和视场角对应的地面覆盖半径。
        for name, state in obs["aircraft"].items():
            print(
                f"{name}  位置={state['position']}  视场角={state['camera_fov_deg']}°  覆盖半径={state['cover_radius']:.1f}m"
            )


if __name__ == "__main__":
    main()
