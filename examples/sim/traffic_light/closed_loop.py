"""用检测区域的占有率决定是否切换相位。替换 policy 即可在相同场景下验证训练好的模型。"""

from pathlib import Path

from tshub import TSHub

JUNCTION = "htddj_gsndj"


def occupancy_policy(signal):
    # 一个简单的示例规则。比较当前放行方向与其余方向的检测区域占有率之和。
    occupancy = signal["last_step_occupancy"]
    green = signal["this_phase"]
    served = sum(value for value, allowed in zip(occupancy, green) if allowed)
    waiting = sum(occupancy) - served
    return int(waiting > served)


def evaluate(policy):
    # 运行 360 秒，让策略经历不同方向的车流变化。
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        traffic_light=True,
        step_length=1,
        end_time=360,
    ) as control:
        obs, info = control.reset(seed=42)
        while not info["done"]:
            signal = obs["traffic_light"][JUNCTION]
            choice = policy(signal)
            peak = max(signal["last_step_occupancy"], default=0)
            print(f"t={info['time']:g}s  最大占有率={peak:.1%}  动作={choice}")
            # 只提交本次决策。下一次调用策略时使用仿真反馈的新状态。
            actions = {"traffic_light": {JUNCTION: choice}}
            obs, info = control.step_until_ready(actions, module="traffic_light")


if __name__ == "__main__":
    evaluate(occupancy_policy)
