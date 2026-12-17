"""导出行程、每步汇总、全局统计和信号灯日志，每次 reset 保留上一轮结果。"""

import shutil
from pathlib import Path

from tshub import Scenario, SumoConfig, SumoOutputs, TSHub

HERE = Path(__file__).resolve().parent


def main():
    output = HERE / "_outputs" / "statistics"
    output.mkdir(parents=True, exist_ok=True)
    # 信号灯输出与其配置文件在同一目录，复制配置以免把结果写进输入目录。
    additional = [shutil.copy(path, output) for path in sorted((HERE / "add").glob("*.add.xml"))]
    outputs = SumoOutputs(
        tripinfo=str(output / "tripinfo.out.xml"),
        summary=str(output / "summary.out.xml"),
        statistic=str(output / "statistic.out.xml"),
        additional_files=[str(path) for path in additional],
    )
    scenario = Scenario.load(
        Path(__file__).resolve().parents[2] / "sample_scenes/single_junction/scene.tshub.yaml"
    )
    config = SumoConfig(outputs=outputs)
    with TSHub(scenario, sumo=config, end_time=100) as statistics:
        for seed in (1, 2, 3):
            _, info = statistics.reset(seed=seed)
            while not info["done"]:
                _, info = statistics.step()
    print(f"已保存三轮统计结果到 {output}")


if __name__ == "__main__":
    main()
