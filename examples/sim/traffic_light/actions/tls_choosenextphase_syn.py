"""
Choose Next Phase 的同步版本: 保持相位时也多持续一个黄灯时间, 多个路口在同一时刻决策
"""

from pathlib import Path

from tshub import TrafficLightConfig, TSHub

TLS_ID = "htddj_gsndj"


def main():
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=120,
        traffic_light=TrafficLightConfig(
            ids=[TLS_ID], action_type="choose_next_phase_syn", decision_interval=5
        ),
    ) as signal_control:
        obs, info = signal_control.reset(seed=42)
        phase = 0
        while not info["done"]:
            actions = {}
            if TLS_ID in info["ready"]["traffic_light"]:  # 到了决策时间才需要给出动作
                actions[TLS_ID] = phase
                phase = (phase + 1) % 4
                print(
                    f"t={info['time']:g}s  当前灯色={obs['traffic_light'][TLS_ID]['signal_state']}  动作={actions[TLS_ID]}"
                )
            obs, info = signal_control.step({"traffic_light": actions})


if __name__ == "__main__":
    main()
