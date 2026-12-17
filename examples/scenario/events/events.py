"""
在 single_junction 上生成特殊交通事件 (事故、重大事故、施工、故障车) 的路线文件并运行 SUMO 验证.
"""

import json
import subprocess
from pathlib import Path

import sumolib

from tshub.scenario.demand import make_events, read_lengths, write_event_routes

HERE = Path(__file__).resolve().parent
DATA = HERE / "../../sample_scenes/single_junction"
OUT = HERE / "_outputs/events"
OUT.mkdir(parents=True, exist_ok=True)

net = DATA / "network/single_junction.net.xml"
lengths = read_lengths()
events = make_events(net, count=4, seed=1, lengths=lengths)
write_event_routes(events, OUT / "events.rou.xml", lengths)
(OUT / "events.json").write_text(json.dumps(events, indent=1), encoding="utf-8")
for event in events:
    print(
        f"{event['kind']:15s} edge {event['edge']:18s} lanes {event['lanes']} "
        f"props {len(event['items'])} people {len(event['people'])}"
    )

subprocess.run(
    [
        sumolib.checkBinary("sumo"),
        "-n",
        str(net),
        "-r",
        f"{OUT / 'events.rou.xml'},{DATA / 'routes/straight.rou.xml'}",
        "--end",
        "300",
        "--no-step-log",
        "--duration-log.statistics",
        "--statistic-output",
        str(OUT / "statistics.xml"),
    ],
    check=True,
)
print("SUMO statistics:", OUT / "statistics.xml")
