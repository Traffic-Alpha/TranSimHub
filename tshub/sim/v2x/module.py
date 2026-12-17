"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: v2x 模块: 与内容无关的消息信道
+ 节点: 联网车辆 (V2XConfig.vehicles), 路侧单元 (默认每个信号灯路口一个, id 与信号灯相同), 飞行器;
  位置每一步从其他模块的 obs 中读取, 所以 v2x 模块在其他模块之后 observe;
+ 发送: actions['v2x'] = {node_id: [Message, ...]} (与其他模块一样以对象 id 为 key, 需要与 Message.src 相同),
  或者 V2XConfig.periodic 中的周期消息; 发送节点不存在 (例如车辆已经离开路网) 的消息记入 info['rejected']['v2x'];
+ info['ready']['v2x']: 发送队列空闲的节点 (新消息可以立即开始发送);
+ 接收: obs['v2x'] = {node_id: [received, ...]}, 只包含这一步收到消息的节点;
  received = {'src', 'dst', 'topic', 'payload', 'size_bits', 'sent_time', 'received_time', 'latency', 'snr_db'}.

一条消息的传输 (信道模型见 channels.py):
    1. 排队: 同一个发送节点一次只发一条消息, 开始时间 = max(当前时间, 上一条发完的时间);
    2. 单播 (dst 为 id): 抽样瞬时 SNR gamma (瑞利衰落); gamma < min_snr 时丢失,
       否则速率 R = B * min(log2(1 + gamma), max_spectral_efficiency) (自适应调制编码);
       广播 (dst 为 'broadcast' 或节点类型): 固定速率 broadcast_rate_bps 发一次, 每个接收方独立判断
       gamma >= 2^(R/B) - 1 时收到 (与 channels.outage_probability 一致);
    3. 传输时间 = 大小 / 速率, 到达时间 = 开始时间 + 传输时间 (传播时延 d/c 在 1 km 内 < 4 us, 忽略);
    4. 到达时间不超过当前仿真时间的消息在这一步交付; 大消息 (例如图像) 可能要几步之后才到达.
    丢包按整条消息判断 (不分片, 不重传): 大消息只要丢失就整条收不到.
LastEditTime: 2026-11-25
"""

import math
from copy import deepcopy
from typing import Any

import numpy as np

from tshub.sim.base_module import BaseModule
from tshub.sim.v2x.channels import ChannelModel, Node, link_kind, outage_probability, shannon_rate
from tshub.sim.v2x.messages import BROADCAST_TARGETS, Context, Message, payload_size_bits


class V2XModule(BaseModule):
    name = "v2x"
    uses_obs = True  # observe 需要其他模块的 obs (节点的位置)

    def __init__(self, sumo, clock, config, seed=None) -> None:
        super().__init__(sumo, clock, config, seed)
        c = config
        self.rng = np.random.default_rng(seed)  # 由 env.reset 的种子派生, 每一轮的衰落不同
        self.channel = ChannelModel(
            c.carrier_ghz, c.bandwidth_hz, c.radios(), c.a2g_params(), self.rng, c.shadowing
        )
        self._vehicle_selector = c.vehicles if isinstance(c.vehicles, str) else set(c.vehicles)
        self.rsu_positions = self._rsu_positions(c.rsu)
        self.nodes: dict[str, Node] = {}
        self.obs: dict[str, Any] = {}  # 上一次的 obs, 周期消息使用
        self.busy_until: dict[str, float] = {}  # 每个发送节点的发送队列在什么时候空闲
        self.inbox = {}
        self.in_flight: list[tuple[float, str, dict[str, Any]]] = []  # (到达时间, 接收节点, received)
        self.start_s = clock.time_s  # 周期消息从仿真开始时起每 interval 秒发送一次
        # 统计: 发送的消息数, 每个接收方算一次的送达 / 丢失数
        self.stats = {
            "sent": 0,
            "delivered": 0,
            "lost_channel": 0,
            "lost_range": 0,
            "lost_left": 0,
            "bits_sent": 0,
        }

    # ------------------------------------------------------------------
    # 节点
    # ------------------------------------------------------------------
    def _rsu_positions(self, rsu) -> dict[str, tuple[float, float, float]]:
        """路侧单元的位置 (地面, 不含天线高度): 'traffic_light' 时放在每个信号灯路口的中心"""
        if rsu is None:
            return {}
        if rsu != "traffic_light":
            return {
                rsu_id: (float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0)
                for rsu_id, p in rsu.items()
            }
        positions = {}
        junctions = set(self.sumo.junction.getIDList())
        for tls_id in self.sumo.trafficlight.getIDList():
            if tls_id in junctions:  # 信号灯与路口同名 (netconvert 的默认情况)
                x, y = self.sumo.junction.getPosition(tls_id)
            else:  # 否则取受控车道停止线 (车道终点) 的中心
                ends = []
                for lane in set(self.sumo.trafficlight.getControlledLanes(tls_id)):
                    shape = self.sumo.lane.getShape(lane)
                    if shape:
                        ends.append(shape[-1])
                if not ends:
                    continue
                x, y = sum(p[0] for p in ends) / len(ends), sum(p[1] for p in ends) / len(ends)
            positions[tls_id] = (x, y, 0.0)
        return positions

    def _update_nodes(self, obs: dict[str, Any]) -> None:
        """从 obs 中更新节点 (位置 + 天线高度)"""
        radios = self.channel.radios
        nodes: dict[str, Node] = {}

        def register(node_id: str, kind: str, position: tuple[float, float, float]) -> None:
            if node_id in BROADCAST_TARGETS:
                raise ValueError(f"v2x 节点 id {node_id!r} 与广播保留目标 {BROADCAST_TARGETS} 冲突.")
            if node_id in nodes:
                raise ValueError(
                    f"v2x 节点 id {node_id!r} 冲突: 已注册为 {nodes[node_id].kind!r}, 无法重复注册为 {kind!r}."
                )
            nodes[node_id] = Node(node_id, kind, position)

        for rsu_id, (x, y, z) in self.rsu_positions.items():
            register(rsu_id, "rsu", (x, y, z + radios["rsu"].antenna_height))
        selector = self._vehicle_selector
        for veh_id, v in obs.get("vehicle", {}).items():
            if (
                selector == "all"
                or (selector == "controlled" and v.get("controlled"))
                or (not isinstance(selector, str) and veh_id in selector)
            ):
                pos3d = v.get("position_3d")
                x, y, z = pos3d if pos3d is not None else (*v["position"], 0.0)
                register(veh_id, "vehicle", (x, y, z + radios["vehicle"].antenna_height))
        for aircraft_id, a in obs.get("aircraft", {}).items():
            x, y, z = a["position"]
            register(aircraft_id, "aircraft", (x, y, z + radios["aircraft"].antenna_height))
        left = [n for n in self.nodes if n not in nodes]
        if left:
            self.channel.forget(left)
            for n in left:
                self.busy_until.pop(n, None)
        self.nodes = nodes

    def link(self, a: str, b: str) -> dict[str, float]:
        """链路 a -> b 当前的状态, 用于规划 (例如无人机保持连通):
        distance (m), path_loss (dB), snr_db (平均), rate_bps (平均 SNR 下的单播速率), broadcast_loss (广播的丢包率)"""
        tx, rx = self.nodes[a], self.nodes[b]
        c = self.config
        # 只查询: 不抽样阴影衰落, 不改变随机数的状态 (否则调用 link 会改变之后的丢包结果)
        snr = self.channel.mean_snr_db(tx, rx, self.clock.time_s, update=False)
        return {
            "kind": link_kind(tx.kind, rx.kind),
            "distance": math.dist(tx.position, rx.position),
            "path_loss": self.channel.path_loss(tx, rx),
            "snr_db": snr,
            "rate_bps": shannon_rate(10 ** (snr / 10), c.bandwidth_hz, c.max_spectral_efficiency),
            "broadcast_loss": outage_probability(snr, c.broadcast_rate_bps, c.bandwidth_hz),
        }

    def neighbors(self, node_id: str, kind: str | None = None) -> list[str]:
        """max_range 以内的节点 (可以按类型筛选)"""
        me = self.nodes[node_id]
        return [
            n.id
            for n in self.nodes.values()
            if n.id != node_id
            and (kind is None or n.kind == kind)
            and math.dist(n.position, me.position) <= self.config.max_range
        ]

    # ------------------------------------------------------------------
    # 发送
    # ------------------------------------------------------------------
    @staticmethod
    def _size(message):
        return message.size_bits if message.size_bits is not None else payload_size_bits(message.payload)

    def prepare(self, actions):
        packets = {}
        for node_id, messages in actions.items():
            if messages is None:
                continue
            if not isinstance(messages, list) or not messages:
                raise TypeError(f"v2x[{node_id!r}] requires a nonempty list of Message objects")
            packets[node_id] = []
            for message in messages:
                if not isinstance(message, Message):
                    raise TypeError(f"v2x[{node_id!r}] requires Message objects")
                if message.src != node_id:
                    raise ValueError(f"Message source {message.src!r} differs from node {node_id!r}")
                packets[node_id].append((message, self._size(message)))
        return packets

    def apply(self, actions):
        for node_id, packets in actions.items():
            if node_id not in self.nodes:
                self.reject(node_id)
                continue
            for message, size in packets:
                self._send(message, size)

    def before_step(self) -> None:
        """周期消息: 到时间的 Periodic 为每个 src 节点生成 payload 并发送"""
        now = self.clock.time_s
        for rule in self.config.periodic:
            # 按仿真开始时间的整数倍发送 (SimClock.every), 而不是「上一次 + interval」: 后者在 interval 不是步长的整数倍时会越来越晚
            if not self.clock.every(rule.interval, self.start_s):
                continue
            context = Context(self.obs, self.sumo, now)
            sources = (
                [n.id for n in self.nodes.values() if n.kind == rule.src]
                if isinstance(rule.src, str)
                else [s for s in rule.src if s in self.nodes]
            )
            for src in sources:
                payload = rule.payload(src, context)
                if payload is not None:
                    message = Message(src, rule.dst, payload, rule.size_bits, rule.topic)
                    self._send(message, self._size(message))

    def _send(self, message: Message, size: int) -> None:
        dst = message.dst
        if isinstance(dst, str) and dst in BROADCAST_TARGETS:
            self._broadcast(message, size)
        else:  # 多个接收方时依次单播 (排在同一个发送队列中)
            for d in [dst] if isinstance(dst, str) else list(dst):
                self._unicast(message, d, size)

    def _queue(self, src: str, duration: float) -> tuple[float, float]:
        """发送队列: 返回 (开始时间, 结束时间), 并把队列占用到结束时间"""
        now = self.clock.time_s
        start = max(now, self.busy_until.get(src, now))
        self.busy_until[src] = start + duration
        return start, start + duration

    def _deliver(self, message: Message, tx: Node, rx: Node, size: int, arrival: float, gamma: float) -> None:
        now = self.clock.time_s
        self.in_flight.append(
            (
                arrival,
                rx.id,
                {
                    "src": tx.id,
                    "dst": rx.id,
                    "topic": message.topic,
                    "payload": deepcopy(message.payload),
                    "size_bits": size,
                    "sent_time": now,
                    "received_time": arrival,
                    "latency": arrival - now,
                    "snr_db": 10 * math.log10(max(gamma, 1e-12)),
                },
            )
        )

    def _unicast(self, message: Message, dst: str, size: int) -> None:
        """单播: 自适应速率 R = B * min(log2(1 + gamma), 最大频谱效率); gamma < min_snr 时丢失"""
        if dst == message.src:
            return
        self.stats["sent"] += 1
        self.stats["bits_sent"] += size
        c, tx, now = self.config, self.nodes[message.src], self.clock.time_s
        rx = self.nodes.get(dst)
        if rx is None or math.dist(tx.position, rx.position) > c.max_range:
            self.stats["lost_range"] += 1
            return
        gamma = self.channel.sample_snr(self.channel.mean_snr_db(tx, rx, now))
        if gamma < 10 ** (c.min_snr_db / 10):
            self.stats["lost_channel"] += 1  # 没有建立连接, 不占用发送队列
            return
        _, arrival = self._queue(tx.id, size / shannon_rate(gamma, c.bandwidth_hz, c.max_spectral_efficiency))
        self._deliver(message, tx, rx, size, arrival, gamma)

    def _broadcast(self, message: Message, size: int) -> None:
        """广播: 固定速率发一次, 范围内的每个接收方独立判断 gamma >= 2^(R/B) - 1"""
        self.stats["sent"] += 1
        self.stats["bits_sent"] += size
        c, tx, now = self.config, self.nodes[message.src], self.clock.time_s
        _, arrival = self._queue(tx.id, size / c.broadcast_rate_bps)
        spectral_eff = c.broadcast_rate_bps / c.bandwidth_hz
        threshold = float("inf") if spectral_eff > 1000.0 else 2.0**spectral_eff - 1.0
        for rx in self.nodes.values():
            if rx.id == tx.id or message.dst not in ("broadcast", rx.kind):
                continue
            if math.dist(tx.position, rx.position) > c.max_range:  # 范围外的节点不是接收方, 不计入丢包
                continue
            gamma = self.channel.sample_snr(self.channel.mean_snr_db(tx, rx, now))
            if gamma < threshold:
                self.stats["lost_channel"] += 1
            else:
                self._deliver(message, tx, rx, size, arrival, gamma)

    # ------------------------------------------------------------------
    # BaseModule
    # ------------------------------------------------------------------
    def synchronize(self, obs) -> None:
        """交付到达时间不超过当前时间的消息, 然后用这一步的 obs 更新节点 (下一步发送时使用)"""
        obs = obs or {}
        self.obs = deepcopy(obs) if self.config.periodic else {}
        self._update_nodes(obs)
        now = self.clock.time_s
        inbox: dict[str, list[dict[str, Any]]] = {}
        pending = []
        for arrival, rx, received in self.in_flight:
            if arrival > now + 1e-9:
                pending.append((arrival, rx, received))
            elif rx in self.nodes:
                inbox.setdefault(rx, []).append(received)
                self.stats["delivered"] += 1
            else:  # 接收方在消息到达之前离开了路网
                self.stats["lost_left"] += 1
        self.in_flight = pending
        for messages in inbox.values():
            messages.sort(key=lambda m: m["received_time"])
        self.inbox = inbox

    def observe(self):
        return deepcopy(self.inbox)

    def ready(self) -> list[str]:
        # 发送队列空闲的节点; 其他节点也可以发送, 但消息要排在队列中正在发送的消息之后
        now = self.clock.time_s
        return [n for n in self.nodes if self.busy_until.get(n, now) <= now + 1e-9]
