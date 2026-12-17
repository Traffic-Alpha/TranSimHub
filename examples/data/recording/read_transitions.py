"""将录制的信号灯决策导出为训练样本。输入 signal_demonstration.py 生成的回合目录。"""

import argparse
import json
from pathlib import Path

from tshub.data import EpisodeReader


def signal_samples(episode):
    for before, after in episode.transitions():
        # 等待步骤没有已执行的信号灯指令。保持相位是有效动作 0，不能按真假过滤。
        for junction, action in after["accepted"].get("traffic_light", {}).items():
            state = before["state"]["traffic_light"][junction]
            yield {
                "tick": before["tick"],
                "junction": junction,
                "lights": state["signal_state"],
                "occupancy_by_movement": dict(zip(state["movement_ids"], state["last_step_occupancy"])),
                "green_by_movement": dict(zip(state["movement_ids"], state["this_phase"])),
                "queue_by_movement": dict(zip(state["movement_ids"], state["jam_length_vehicle"])),
                "action": action,
                "next_lights": after["state"]["traffic_light"][junction]["signal_state"],
            }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    episode = EpisodeReader(args.episode)
    # 每行描述一次决策。用决策时的观测预测 action，next_lights 只用于检查结果。
    path = args.episode / "signal_samples.jsonl"
    count = 0
    with path.open("w", encoding="utf-8") as stream:
        for sample in signal_samples(episode):
            stream.write(json.dumps(sample, ensure_ascii=False) + "\n")
            count += 1
    print(f"已导出 {count} 条决策到 {path}")


if __name__ == "__main__":
    main()
