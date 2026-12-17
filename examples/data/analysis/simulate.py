"""
运行 single_junction 场景, 打开常用的 SUMO 输出, 供 read_outputs.py / plot_outputs.py 使用.
+ 命令行输出: tripinfo, fcd, summary, queue, statistic, vehroute;
+ additional 输出: edgeData/laneData (write_meandata), 信号灯 4 种输出 (write_tls_outputs),
  E1/E2 探测器 (场景自带的探测器写到 NUL, 这里复制一份改为写文件).
所有文件写到 _outputs/.
"""

import re
import subprocess
from pathlib import Path

import sumolib

from tshub.scenario.detectors import write_meandata, write_tls_outputs

HERE = Path(__file__).resolve().parent
SCENE = HERE / "../../sample_scenes/single_junction"
OUT = HERE / "_outputs"
END = 1200  # 仿真时长 (s)


def detector_copy(source: Path, target: Path, output: str) -> Path:
    """把探测器的 file="NUL" 改成写到 output (SUMO 的 file 路径相对于 add 文件所在目录)."""
    target.write_text(re.sub(r'file="[^"]*"', f'file="{output}"', source.read_text()))
    return target


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    net = SCENE / "network/single_junction.net.xml"
    additional = [
        detector_copy(SCENE / "detectors/e1_internal.add.xml", OUT / "e1.add.xml", "e1.out.xml"),
        detector_copy(SCENE / "detectors/e2.add.xml", OUT / "e2.add.xml", "e2.out.xml"),
        OUT / "meandata.add.xml",
        OUT / "tls.add.xml",
    ]
    write_meandata(
        OUT / "meandata.add.xml",
        edge_data_file="edgedata.out.xml",
        lane_data_file="lanedata.out.xml",
        period=60,
    )
    # 信号灯输出: SaveTLSStates / SaveTLSProgram / SaveTLSSwitchStates / SaveTLSSwitchTimes_{tls}.out.xml
    write_tls_outputs(net, OUT / "tls.add.xml")

    command = [
        sumolib.checkBinary("sumo"),
        "-n",
        net,
        "-r",
        SCENE / "routes/straight.rou.xml",
        "-a",
        ",".join(str(f) for f in additional),
        "--begin",
        "0",
        "--end",
        str(END),
        "--seed",
        "7",
        "--tripinfo-output",
        OUT / "tripinfo.out.xml",
        "--device.emissions.probability",
        "1",
        "--tripinfo-output.write-unfinished",
        "--fcd-output",
        OUT / "fcd.out.xml",
        "--summary-output",
        OUT / "summary.out.xml",
        "--queue-output",
        OUT / "queue.out.xml",
        "--statistic-output",
        OUT / "statistic.out.xml",
        "--vehroute-output",
        OUT / "vehroute.out.xml",
        "--no-step-log",
        "--no-warnings",
    ]
    subprocess.run([str(c) for c in command], check=True, cwd=OUT)
    print("outputs:", *sorted(p.name for p in OUT.glob("*.out.xml")), sep="\n  ")


if __name__ == "__main__":
    main()
