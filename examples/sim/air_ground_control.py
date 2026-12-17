"""
同时开启车辆、信号灯和飞行器, 联合控制
不同模块的决策频率不同, info['ready'] 给出这一步可以接受动作的对象:
+ traffic_light: 到了决策时间的信号灯 (每 decision_interval 秒, 切换相位时还要加上黄灯时间);
+ vehicle: 受控车辆 (vType 在 VehicleConfig.controlled_vtypes 中, 默认 ('ego',));
+ aircraft: 所有飞行器.
"""

import random
from pathlib import Path

from tshub import TSHub
from tshub.sim.aircraft import Compass


def main():
    rng = random.Random(42)
    with TSHub(Path(__file__).with_suffix(".tshub.yaml")) as joint_control:
        obs, info = joint_control.reset()
        while not info["done"]:
            ready = info["ready"]
            actions = {
                "traffic_light": {
                    tls_id: 1 for tls_id in ready["traffic_light"]
                },  # next_or_not: 1 切换到下一相位
                "vehicle": {veh_id: {"lane_change": rng.randint(0, 3)} for veh_id in ready["vehicle"]},
                "aircraft": {aircraft_id: Compass(5, rng.randrange(8)) for aircraft_id in ready["aircraft"]},
            }
            obs, info = joint_control.step(actions)
            if ready["traffic_light"]:
                print(
                    f"SIM: {info['time']} tls decision, {len(obs['vehicle'])} vehicles, "
                    f"{len(ready['vehicle'])} controlled"
                )


if __name__ == "__main__":
    main()
