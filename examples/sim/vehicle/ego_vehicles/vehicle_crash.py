"""
受控车辆的三种碰撞, 用 Spawn 在 single_junction 中加入车辆
+ rear_end: 前车 3 m/s 慢行, CAV 以 13 m/s (限速 50 km/h 以内) 在同一车道跟在后面 -> 追尾;
+ lane_change: CAV 与旁边车道的车并排, 8 s 时向左变道 -> 侧面碰撞;
+ left_turn: CAV 闯红灯左转, 对向同时到达一辆直行车 -> 路口内碰撞 (无保护左转).
受控车辆的 speedMode = 0 (见 tshub.sim.vehicle.module): traci 给出的速度不会被安全规则修正, 所以会撞上;
对向直行车也是受控车辆, 因为 SUMO 的背景车会主动避让路口内的车辆.
碰撞检测: obs['vehicle'][id]['collided'] 表示这一步是否碰撞, 碰撞的类型由 sumo.simulation.getCollisions() 给出;
路口内部的碰撞需要 --collision.check-junctions.
"""

from pathlib import Path

from tshub import Spawn, SumoConfig, TSHub, VehicleConfig

HERE = Path(__file__).resolve().parent

SCENE_FILE = HERE.parents[2] / "sample_scenes/single_junction/scene.tshub.yaml"
STRAIGHT = ["gsndj_s4", "gsndj_s5"]  # 从南向北直行, 直行车道为 2, 3 (0 是人行道)
LEFT = ["gsndj_s4", "161701303#10"]  # 左转, 左转车道为 4
ONCOMING = ["gsndj_n7", "gsndj_n6"]  # 对向直行

# {名称: (加入的车辆, 每辆车的动作 (vehicle_id, time) -> action)}, 动作格式见 VehicleConfig(action_type='lane_continuous_speed')
SCENARIOS = {
    "rear_end": (
        {
            "slow": Spawn(STRAIGHT, depart_lane="2", depart_pos="80", depart_speed="3"),
            "cav": Spawn(STRAIGHT, depart_lane="2", depart_pos="0", depart_speed="13"),
        },
        lambda veh_id, t: {"lane_change": 0, "target_speed": 3 if veh_id == "slow" else 13},
    ),
    "lane_change": (
        {
            "side": Spawn(STRAIGHT, depart_lane="3", depart_pos="20", depart_speed="10"),
            "cav": Spawn(STRAIGHT, depart_lane="2", depart_pos="20", depart_speed="10"),
        },
        lambda veh_id, t: {"lane_change": 1 if veh_id == "cav" and t >= 8 else 0, "target_speed": 10},
    ),
    "left_turn": (  # 两车同时出发; 对向进口道长 5 m (gsndj_n7 184 m, gsndj_s4 179 m), 从 7 m 处出发, 两车同时到达路口
        {
            "cav": Spawn(LEFT, depart_lane="4", depart_speed="13"),
            "oncoming": Spawn(ONCOMING, depart_lane="3", depart_pos="7", depart_speed="13"),
        },
        lambda veh_id, t: {"lane_change": 0, "target_speed": 13},
    ),
}


def run(name: str) -> None:
    spawn, policy = SCENARIOS[name]
    with TSHub(
        SCENE_FILE,
        step_length=0.1,
        end_time=60,
        sumo=SumoConfig(collision_action="warn", check_junction_collisions=True),
        vehicle=VehicleConfig(action_type="lane_continuous_speed", controlled_vtypes=(), spawn=spawn),
    ) as vehicle_control:
        obs, info = vehicle_control.reset(seed=42)
        while not info["done"]:
            actions = {veh_id: policy(veh_id, info["time"]) for veh_id in info["ready"]["vehicle"]}
            obs, info = vehicle_control.step({"vehicle": actions} if actions else None)
            if obs["vehicle"].get("cav", {}).get("collided"):
                for c in vehicle_control.sumo.simulation.getCollisions():
                    print(
                        f"SIM: [{name}] t={info['time']:.1f} s {c.collider} -> {c.victim}, type={c.type}, lane={c.lane}"
                    )
                break


if __name__ == "__main__":
    for scenario in SCENARIOS:
        run(scenario)
