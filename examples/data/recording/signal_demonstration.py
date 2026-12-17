"""人在决策点选择信号灯动作，录制结束后读取决策前后的状态。"""

import argparse
from pathlib import Path

from tshub import AircraftConfig, Recorder, Scenario, TSHub
from tshub.data import EpisodeReader

JUNCTION = "htddj_gsndj"


def collect(scenario, output, seconds):
    recorder = Recorder(output, metadata={"source": "human", "task": "signal_control"})
    with TSHub(
        scenario,
        traffic_light=True,
        aircraft={"observer": AircraftConfig(position=(1782, 933, 60))},
        recorder=recorder,
        step_length=1,
        end_time=seconds,
    ) as signal_control:
        obs, info = signal_control.reset(seed=42)
        while not info["done"]:
            signal = obs["traffic_light"][JUNCTION]
            print(f"t={info['time']:g}s  灯色={signal['signal_state']}  车辆={len(obs['vehicle'])}")
            for movement, occupancy, queue in zip(
                signal["movement_ids"], signal["last_step_occupancy"], signal["jam_length_vehicle"]
            ):
                if occupancy or queue:
                    print(f"  {movement} 占有率 {occupancy:.1%}，车道平均排队 {queue:g} 辆")

            # 人根据上面的观测决策。做闭环验证时，模型可以在这里给出同样的 0 或 1。
            choice = input("保持 [0]，切换 [1]，结束 [q]  ").strip()
            if choice == "q":
                break
            if choice not in {"0", "1"}:
                continue

            # 只在第一步提交动作。等待下一次决策时，内部每一步仍经过 TSHub._publish。
            actions = {"traffic_light": {JUNCTION: int(choice)}}
            obs, info = signal_control.step_until_ready(actions, module="traffic_light")
    return recorder.directory


def show_decisions(directory):
    """每条样本都用决策前的状态作输入，执行后的记录提供动作标签。"""
    for before, after in EpisodeReader(directory).transitions():
        accepted = after["accepted"].get("traffic_light", {})
        if JUNCTION not in accepted:
            continue  # 跳过等待步骤，保留取值为 0 的“保持”决策。
        signal = before["state"]["traffic_light"][JUNCTION]
        result = after["state"]["traffic_light"][JUNCTION]
        print(
            f"t={before['time_s']:g}s  {signal['signal_state']}  动作={accepted[JUNCTION]}  "
            f"→ t={after['time_s']:g}s  {result['signal_state']}"
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(__file__).parent / "_outputs" / "signals")
    parser.add_argument("--seconds", type=float, default=60)
    args = parser.parse_args()
    directory = collect(
        Scenario.load(Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml"),
        args.output,
        args.seconds,
    )
    print(f"录制目录 {directory}")
    show_decisions(directory)
