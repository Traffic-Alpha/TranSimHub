"""
每个周期对所有绿灯相位的时长进行微调 (秒)
"""

import random
from pathlib import Path

from tshub import TrafficLightConfig, TSHub

TLS_ID = "htddj_gsndj"


def main():
    rng = random.Random(42)
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=120,
        traffic_light=TrafficLightConfig(
            ids=[TLS_ID], action_type="adjust_cycle_duration", decision_interval=None
        ),
    ) as signal_control:
        obs, info = signal_control.reset(seed=42)
        while not info["done"]:
            actions = {}
            if TLS_ID in info["ready"]["traffic_light"]:  # 到了决策时间才需要给出动作
                actions[TLS_ID] = [rng.choice([-5, 0, 5]) for _ in range(4)]
                print(
                    f"t={info['time']:g}s  当前灯色={obs['traffic_light'][TLS_ID]['signal_state']}  动作={actions[TLS_ID]}"
                )
            obs, info = signal_control.step({"traffic_light": actions})


if __name__ == "__main__":
    main()
