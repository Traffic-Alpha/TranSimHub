"""显式加载场景配置文件，查询静态路网。这个示例无需启动仿真。"""

from pathlib import Path

from tshub import Scenario

SAMPLE_SCENES = Path(__file__).resolve().parents[1] / "sample_scenes"


def main():
    for name in ("single_junction", "osm_berlin"):
        for entry in ("scene.tshub.yaml", "scene_with_events.tshub.yaml"):
            scene = Scenario.load(SAMPLE_SCENES / name / entry)
            print(f"{scene.name}  入口 {entry}  交通方案 {scene.config.name}")
            print(f"车道数 {len(scene.network.lanes)}  信号灯数 {len(scene.network.tls)}")
            print(f"事件数 {len(scene.events)}")
            for event in scene.events:
                print(f"  第 {event['begin']} 秒  {event['type']}")


if __name__ == "__main__":
    main()
