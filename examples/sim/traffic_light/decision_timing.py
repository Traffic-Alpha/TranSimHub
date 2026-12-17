"""观察信号灯决策间隔。每秒推进一次，对比保持相位和切换相位的等待时间。"""

from pathlib import Path

from tshub import TSHub

JUNCTION = "htddj_gsndj"


def main():
    # 保持相位要等 5 秒，切换相位还要经过 3 秒黄灯。
    with TSHub(Path(__file__).with_suffix(".tshub.yaml")) as signal_control:
        obs, info = signal_control.reset()
        choice = 0
        while not info["done"]:
            # ready 描述当前能否提交指令。等待期间继续推进，观察灯色变化。
            ready = JUNCTION in info["ready"]["traffic_light"]
            actions = {}
            if ready:
                actions["traffic_light"] = {JUNCTION: choice}
                choice = 1 - choice
            signal = obs["traffic_light"][JUNCTION]
            print(f"t={info['time']:2g}s  灯色={signal['signal_state']}  可决策={ready}  动作={actions}")
            obs, info = signal_control.step(actions)


if __name__ == "__main__":
    main()
