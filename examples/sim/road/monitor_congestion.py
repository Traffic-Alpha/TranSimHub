"""
路段级 (obs['edge']) 与车道级 (obs['lane']) 的交通状态
先看全网最堵的路段, 再下钻到它的车道, 看车道之间的差异.
obs 中只有动态的交通状态; 路段包含哪些车道是静态信息, 从 road_monitor.network.edges[edge_id].lane_ids 查询.
"""

from pathlib import Path

from tshub import TSHub

HERE = Path(__file__).resolve().parent

scene_file = HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml"


def main():
    with TSHub(scene_file, end_time=600, lane=True, edge=True) as road_monitor:
        obs, info = road_monitor.reset(seed=42)
        network = road_monitor.network  # 静态路网在任务初始化时已经可用
        print(f"SIM: {len(obs['lane'])} lanes / {len(obs['edge'])} edges")
        while not info["done"]:
            obs, info = road_monitor.step()
            if info["step"] % 100 == 0:
                edges = obs["edge"]
                mean_congestion = sum(e["speed_relative"] for e in edges.values()) / len(edges)
                print(f"SIM: === Time {info['time']}, 全网平均拥堵指数 {mean_congestion:.2f} ===")
                for edge_id, state in sorted(edges.items(), key=lambda kv: kv[1]["speed_relative"])[:3]:
                    lane_ids = network.edges[edge_id].lane_ids  # 静态: 路段由哪些车道组成
                    lane_detail = " | ".join(
                        f"{l}:{obs['lane'][l]['speed_relative']:.2f}" for l in lane_ids
                    )  # 动态: 每条车道的拥堵
                    print(f"SIM: {edge_id:10s} {state['speed_relative']:.2f}  车道 -> {lane_detail}")


if __name__ == "__main__":
    main()
