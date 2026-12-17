"""
静态路网 network_monitor.network 与每一步的 obs 一起使用
静态路网在初始化时读取, 不放在 obs 中, 两者通过 id (车道, 信号灯) 关联. 例如对每辆车:
+ 所在车道的长度和限速 (network.lanes);
+ 前方信号灯的 link 是什么转向 (obs 中的 next_tls + network.tls[...].connections);
+ 过了这个路口之后的下一个信号灯, 以及距离 (network.tls[...].downstream), 多路口协调 / V2X 转发时使用.
"""

from pathlib import Path

from tshub import TSHub, VehicleConfig

HERE = Path(__file__).resolve().parent


def main():
    with TSHub(
        HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml",
        end_time=300,
        vehicle=VehicleConfig(controlled_vtypes=()),  # 只观测, 所有车辆由 SUMO 控制
    ) as network_monitor:
        obs, info = network_monitor.reset(seed=42)
        network = network_monitor.network
        print(f"SIM: {len(network.lanes)} lanes, {len(network.tls)} tls, {len(network.buildings)} buildings")
        ids, dist = network.tls_adjacency(
            weighted=True, directed=True
        )  # dist[i, j]: 从 ids[i] 到下游 ids[j] 的距离 (m)
        print(f"SIM: tls {ids}\n{dist.round(1)}")

        while not info["done"]:
            obs, info = network_monitor.step()
            if info["step"] % 30 != 0:
                continue
            for veh_id, vehicle in list(obs["vehicle"].items())[:3]:
                lane = network.lanes.get(vehicle["lane_id"])  # 在路口内部时 (':' 开头) 没有
                if lane is None or not vehicle["next_tls"]:
                    continue
                tls_id, link_index, distance, light = vehicle["next_tls"][
                    0
                ]  # 前方信号灯, link, 到停止线的距离, 灯色
                tls = network.tls[tls_id]
                link = next(
                    c for c in tls.connections if c.link_index == link_index
                )  # 这个 link 的转向与驶入的路段
                # 驶入的路段通往哪个下游信号灯 (没有时说明驶出了有信号灯的区域)
                after = next((n for n in tls.downstream if n.edges[0] == link.to_edge), None)
                print(
                    f"SIM: t={info['time']:.0f} {veh_id}: lane {lane.id} ({lane.length:.0f} m, limit {lane.max_speed * 3.6:.0f} km/h), "
                    f"tls {tls_id} in {distance:.0f} m, link {link_index} turns '{link.direction}', light '{light}'"
                    + (f", then tls {after.tls_id} after {after.distance:.0f} m" if after else "")
                )


if __name__ == "__main__":
    main()
