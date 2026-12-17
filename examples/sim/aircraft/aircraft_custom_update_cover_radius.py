"""
自定义地面覆盖半径的计算
默认的覆盖半径只看相机视场角: r = h * tan(FOV / 2), 飞得越高看到的范围越大.
但飞得越高, 每个像素对应的地面距离 (GSD, ground sampling distance) 也越大, 车辆在图像中越小, 最后检测不出来.
这里的自定义模型同时考虑分辨率: GSD 超过阈值时覆盖半径为 0 (拍得到但识别不了).
+ 两架飞行器同时从 100 m 上升;
+ a1 使用默认的覆盖半径 (一直变大), a2 使用考虑分辨率的覆盖半径 (约 144 m 以上变为 0, 见 detectable_cover_radius).
"""

from collections.abc import Sequence
from pathlib import Path

from tshub import AircraftConfig, TSHub
from tshub.sim.aircraft import Compass, camera_cover_radius

IMAGE_WIDTH = 1280  # 图像宽度 (像素)
CAR_LENGTH, MIN_PIXELS = 4.5, 20  # 车长 (m); 检测器需要车辆在图像中至少占多少像素


def detectable_cover_radius(position: Sequence[float], camera_fov_deg: float) -> float:
    """可以检测出车辆的地面范围.

    GSD (m/像素) = 地面视野宽度 / 图像宽度 = 2 * h * tan(FOV / 2) / W (针孔相机, 竖直向下拍摄),
    车辆在图像中的长度 = CAR_LENGTH / GSD, 小于 MIN_PIXELS 时检测不出来.
    """
    radius = camera_cover_radius(position, camera_fov_deg)
    gsd = 2 * radius / IMAGE_WIDTH
    return radius if gsd > 0 and CAR_LENGTH / gsd >= MIN_PIXELS else 0.0


def main():
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=30,
        aircraft={
            "a1": AircraftConfig(position=(1700, 1050, 100), action_type="vertical_movement"),
            "a2": AircraftConfig(
                position=(1880, 830, 100),
                action_type="vertical_movement",
                color=(0, 255, 0),
                custom_update_cover_radius=detectable_cover_radius,
            ),
        },
    ) as flight_control:
        obs, info = flight_control.reset(seed=42)
        while not info["done"]:
            obs, info = flight_control.step(
                {"aircraft": {"a1": Compass(5, 1), "a2": Compass(5, 1)}}
            )  # 向上飞
            print(
                f"SIM: {info['time']} "
                + ", ".join(
                    f"{a}: z={s['position'][2]:.0f} m, cover={s['cover_radius']:.1f} m"
                    for a, s in obs["aircraft"].items()
                )
            )


if __name__ == "__main__":
    main()
