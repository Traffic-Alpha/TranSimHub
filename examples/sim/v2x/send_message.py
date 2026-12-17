"""无人机将当前位置单播给路侧单元。发送和接收可能发生在不同的仿真步。"""

from pathlib import Path

from tshub import AircraftConfig, TSHub, V2XConfig
from tshub.sim.v2x import Message


def main():
    aircraft = {"observer": AircraftConfig(position=(1782, 933, 60))}
    radio = V2XConfig(rsu={"junction": (1782, 933, 6)}, shadowing=False)
    with TSHub(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml",
        aircraft=aircraft,
        v2x=radio,
        end_time=5,
    ) as uplink:
        obs, info = uplink.reset(seed=42)
        position = obs["aircraft"]["observer"]["position"]
        packet = Message("observer", "junction", payload={"position": position})
        # 动作以发送方 ID 为键，观测按接收方 ID 取出本步到达的消息。
        obs, info = uplink.step({"v2x": {"observer": [packet]}})
        while not obs["v2x"].get("junction") and not info["done"]:
            obs, info = uplink.step()
        for message in obs["v2x"].get("junction", []):
            print(f"t={info['time']:g}s  路侧单元收到位置 {message['payload']['position']}")


if __name__ == "__main__":
    main()
