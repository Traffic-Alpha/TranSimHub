"""读取指定路口的灯色和各转向的排队长度。"""

from pathlib import Path

from tshub import TrafficLightConfig, TSHub

JUNCTION = "htddj_gsndj"


def main():
    signals = TrafficLightConfig(ids=[JUNCTION])
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        traffic_light=signals,
        end_time=350,
    ) as monitoring:
        obs, info = monitoring.reset(seed=42)
        while not info["done"]:
            obs, info = monitoring.step()
            if info["step"] % 25 == 0:
                signal = obs["traffic_light"][JUNCTION]
                # 两个列表按同一顺序排列。movement 表示一个进口道上的转向。
                queues = dict(zip(signal["movement_ids"], signal["jam_length_vehicle"]))
                print(f"t={info['time']:g}s  灯色={signal['signal_state']}  排队车辆数={queues}")


if __name__ == "__main__":
    main()
