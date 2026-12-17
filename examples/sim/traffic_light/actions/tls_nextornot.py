"""
使用 Next or Not 控制信号灯: 1 切换到下一个相位, 0 保持当前相位
"""

from pathlib import Path

from tshub import TrafficLightConfig, TSHub

TLS_ID = "htddj_gsndj"


def main():
    with TSHub(
        Path(__file__).resolve().parents[3] / "sample_scenes/single_junction/scene.tshub.yaml",
        end_time=120,
        traffic_light=TrafficLightConfig(ids=[TLS_ID], action_type="next_or_not", decision_interval=5),
    ) as signal_control:
        obs, info = signal_control.reset(seed=42)
        action = 0
        while not info["done"]:
            actions = {}
            if TLS_ID in info["ready"]["traffic_light"]:  # 到了决策时间才需要给出动作
                actions[TLS_ID] = action
                action = 1 - action
                print(
                    f"t={info['time']:g}s  当前灯色={obs['traffic_light'][TLS_ID]['signal_state']}  动作={actions[TLS_ID]}"
                )
            obs, info = signal_control.step({"traffic_light": actions})


if __name__ == "__main__":
    main()
