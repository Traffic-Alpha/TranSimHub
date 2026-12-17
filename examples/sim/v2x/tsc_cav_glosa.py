"""
信号灯与 CAV 的协调 (GLOSA: Green Light Optimal Speed Advisory) + 绿灯延长
+ 路口的路侧单元每 0.5 s 通过 I2V 广播 SPaT (每个 link 未来的绿灯时间窗, 见 tshub.sim.v2x.spat);
+ CAV (Waypoints 控制) 收到 SPaT 后选择车速, 尽量在绿灯时到达停止线, 避免停车 (GLOSA);
+ 绿灯延长 (类似 SAE J2735 的优先请求 SRM / SSM): 路口在 SPaT 中告诉 CAV 最多可以延长 MAX_EXTENSION 秒,
  CAV 规划时把绿灯结束时间看作 end + MAX_EXTENSION, 并每 0.5 s 通过 V2I 把预计到达时间 (ETA) 发给路口;
  绿灯快结束而 CAV 马上就到时, 路口延长绿灯. 这是 V2I 上行的用法;
+ 两个场景, 统计 CAV 的停车次数, 通过路口的时间与油耗:
  A. CAV 从远处出发, 按原速度会遇到红灯: 对比没有通信 (只能看到眼前的灯色) / 有通信 / 通信距离只有 150 m;
  B. CAV 按原速度会在左转绿灯结束后约 3 s 到达: 对比没有通信 / GLOSA / GLOSA + 绿灯延长.
运行: python tsc_cav_glosa.py
"""

import math
from pathlib import Path

from tshub import Release, Spawn, TSHub, V2XConfig, VehicleConfig
from tshub.sim.utils.trajectory import cumulative_length, point_at_distance
from tshub.sim.v2x import Periodic, spat
from tshub.sim.vehicle import Waypoints

TLS = "htddj_gsndj"
ROUTE = ["gsndj_s4", "161701303#10"]  # 左转
CRUISE, MIN_SPEED = 12.0, 3.0  # 期望速度 / GLOSA 建议的最低速度 (m/s)
ACCEL, DECEL = 1.5, 2.5  # 规划使用的加速度 / 减速度 (m/s^2)
STOP_MARGIN = 3.0  # 停车时与停止线保持的距离 (m)
HORIZON, DT = 3.0, 0.5  # 每次规划 3 s, 每 0.5 s 一个点
MAX_EXTENSION = 8.0  # 绿灯最多延长的时间 (s)


def glosa_speed(distance: float, windows, now_offset: float, extension: float = 0.0) -> float:
    """在哪个绿灯时间窗到达: 选择第一个「以 [MIN_SPEED, CRUISE] 内的速度能在窗内到达」的时间窗

    windows 是相对于 SPaT 发送时刻的 [(start, end)], now_offset = 现在 - 发送时刻 (消息的年龄);
    extension 为路口可以延长的绿灯时间, 绿灯的结束时间按 end + extension 计算.
    到达时间 t = distance / v, 需要 start <= t <= end:
        v_max = distance / max(start, eps) (不能早于绿灯开始), v_min = distance / end (不能晚于绿灯结束),
    取 [v_min, v_max] 与 [MIN_SPEED, CRUISE] 的交集中最大的速度 (尽快通过).
    没有可行的时间窗时返回 None (按红灯停车处理).
    """
    for start, end in windows:
        # 留 1 s 余量, 不在绿灯最后一刻到达; 路口可以延长 extension 秒 (由 CAV 的 ETA 上行消息触发)
        start, end = start - now_offset, end - now_offset - 1.0 + extension
        if end <= 0:
            continue
        v_high = CRUISE if start <= 0 else min(CRUISE, distance / start)
        v_low = max(MIN_SPEED, distance / end)
        if v_low <= v_high:
            return v_high
    return None


class CavPlanner:
    """沿 reference_path 生成 Waypoints, 速度受 GLOSA 建议, 红灯与前车限制"""

    def __init__(self, use_v2x: bool) -> None:
        self.use_v2x = use_v2x
        self.spat = None  # 最近收到的 SPaT

    def plan(self, cav, now: float):
        path = cav["reference_path"]
        if len(path) < 2:
            return None
        cum_s = cumulative_length(path)
        target, stop_at = CRUISE, cum_s[-1]
        if cav["leader"] is not None:  # 前车: 在前车后面停下
            stop_at = min(stop_at, cav["leader"][1] - STOP_MARGIN)
        if cav["next_tls"]:
            tls_id, link, distance, state = cav["next_tls"][0]
            advice = None
            if self.use_v2x and self.spat is not None and self.spat["tls_id"] == tls_id:
                advice = glosa_speed(
                    distance,
                    self.spat["green_windows"].get(link, []),
                    now - self.spat["time"],
                    self.spat.get("max_extension", 0.0),
                )
            if advice is not None:
                target = advice
                # SPaT 说到达时是绿灯; 但如果现在是红灯且按当前速度会在绿灯前到达, 仍然保留停车约束 (安全)
                if (
                    state in "rRyY"
                    and distance / max(cav["speed"], 0.1) < self._time_to_green(link, now) - 0.5
                ):
                    stop_at = min(stop_at, distance - STOP_MARGIN)
            elif state in "rRyY":  # 没有 SPaT (或没有可行的时间窗): 只能看到眼前的红灯, 在停止线前停车
                stop_at = min(stop_at, distance - STOP_MARGIN)
        # 速度曲线: v_k = min(target, v_{k-1} + a*dt, sqrt(2 b (stop - s))), 减速到 target 时最多 DECEL
        points, s, v = [], 0.0, cav["speed"]
        stop_at = max(0.0, min(stop_at, cum_s[-1]))
        for _ in range(int(HORIZON / DT)):
            v = max(min(target, v + ACCEL * DT), v - DECEL * DT)
            v = min(v, math.sqrt(2 * DECEL * max(0.0, stop_at - s)))
            s = min(stop_at, s + v * DT)
            points.append(point_at_distance(path, cum_s, s)[0])
        return Waypoints(points, dt=DT)

    def _time_to_green(self, link: int, now: float) -> float:
        for start, end in self.spat["green_windows"].get(link, []):
            if end - (now - self.spat["time"]) > 0:
                return max(0.0, start - (now - self.spat["time"]))
        return math.inf


def eta_payload(cav_id, context):
    """CAV 的上行消息: 前方信号灯, link 与按当前速度估计的到达时间"""
    cav = context.obs.get("vehicle", {}).get(cav_id)
    if cav is None or not cav["next_tls"]:
        return None
    tls_id, link, distance, _ = cav["next_tls"][0]
    return {"tls_id": tls_id, "link": link, "eta": distance / max(cav["speed"], 0.5), "time": context.time}


def run(name: str, use_v2x: bool, max_range: float = 1000.0, extend_green: bool = False, depart: float = 5.0):
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        step_length=0.1,
        end_time=160,
        vehicle=VehicleConfig(
            controlled_vtypes=(),
            reference_path_length=60.0,
            spawn={"cav": Spawn(route=ROUTE, depart=depart, depart_speed=str(CRUISE))},
        ),
        v2x=V2XConfig(
            vehicles="controlled",
            max_range=max_range,
            periodic=[
                Periodic(
                    "rsu",
                    lambda node, c: {
                        **spat(c.sumo, node, c.time),
                        "max_extension": MAX_EXTENSION if extend_green else 0.0,
                    },
                    interval=0.5,
                    dst="vehicle",
                    topic="spat",
                ),
                Periodic("vehicle", eta_payload, interval=0.5, dst=TLS, topic="eta"),
            ],
        ),
    ) as speed_advisory:
        planner = CavPlanner(use_v2x)
        obs, info = speed_advisory.reset(seed=1)
        last_plan, stops, stopped, fuel, extended = -math.inf, 0, False, 0.0, 0.0
        t_start = t_pass = None
        while not info["done"]:
            now = info["time"]
            # 1. 接收: CAV 记录最新的 SPaT; 路口处理 CAV 的 ETA (绿灯延长)
            for msg in obs["v2x"].get("cav", []):
                if msg["topic"] == "spat":
                    planner.spat = msg["payload"]
            for msg in obs["v2x"].get(TLS, []):
                if extend_green and msg["topic"] == "eta":
                    extended += maybe_extend(speed_advisory, msg["payload"], now, extended)
            # 2. CAV 控制
            actions = {}
            cav = obs["vehicle"].get("cav")
            if cav is not None and "cav" in info["ready"]["vehicle"]:
                t_start = now if t_start is None else t_start
                fuel += cav["fuel_consumption"] * 0.1 / 1000  # mg/s * s -> g
                if cav["speed"] < 0.5 and not stopped:
                    stops, stopped = stops + 1, True
                elif cav["speed"] > 1.0:
                    stopped = False
                if cav["road_id"] == ROUTE[-1]:  # 通过路口
                    t_pass = now
                    actions["cav"] = Release()
                elif now - last_plan >= DT - 1e-6:
                    command = planner.plan(cav, now)
                    if command is not None:
                        actions["cav"] = command
                        last_plan = now
            obs, info = speed_advisory.step({"vehicle": actions} if actions else None)
            if t_pass is not None:
                break
        stats = speed_advisory.modules["v2x"].stats
    travel = (t_pass - t_start) if t_pass is not None else math.nan
    print(
        f"{name:28s} stops={stops}  time to pass={travel:6.1f} s  fuel={fuel:6.1f} g  "
        f"green extended={extended:4.1f} s  v2x delivered={stats['delivered']} lost={stats['lost_channel']}"
    )


def maybe_extend(speed_advisory, eta, now, extended):
    """绿灯延长: CAV 的 link 现在是绿灯, 本相位剩余时间 < ETA <= 剩余时间 + 可以延长的时间时, 延长到 ETA + 1 s"""
    tls = speed_advisory.sumo.trafficlight
    state, remaining = tls.getRedYellowGreenState(TLS), tls.getNextSwitch(TLS) - now
    budget = MAX_EXTENSION - extended
    if state[eta["link"]] in "gG" and remaining < eta["eta"] <= remaining + budget:
        extra = eta["eta"] + 1.0 - remaining
        tls.setPhaseDuration(TLS, remaining + extra)
        return extra
    return 0.0


if __name__ == "__main__":
    print("A. CAV would meet a red light")
    run("no v2x (sees the light only)", use_v2x=False)
    run("v2x GLOSA", use_v2x=True)
    run("v2x GLOSA, range 150 m", use_v2x=True, max_range=150.0)
    # 左转绿灯为 t = 30 ~ 36 s; 进口道约 180 m, t = 25 s 以 12 m/s 出发时在绿灯结束后约 3 s 到达停止线
    print("B. CAV would arrive about 3 s after the green ends")
    run("no v2x (sees the light only)", use_v2x=False, depart=25.0)
    run("v2x GLOSA", use_v2x=True, depart=25.0)
    run("v2x GLOSA + green extension", use_v2x=True, extend_green=True, depart=25.0)
