"""
用 simulate.py 生成的输出画常用的图, 图片保存在 _outputs/.
"""

from pathlib import Path

from tshub.data.analysis import Queue, Routes, Summary, TLSProgram
from tshub.data.analysis.plots import plot_lines, plot_phase_shares

OUT = Path(__file__).resolve().parent / "_outputs"

if __name__ == "__main__":
    # 路网中运行 / 停车的车辆数 (每一步)
    summary = Summary(OUT / "summary.out.xml").df.set_index("time")
    plot_lines(
        {"Running": summary["running"], "Halting": summary["halting"]},
        OUT / "vehicles.png",
        title="Vehicles in the network",
        ylabel="Vehicles",
    )

    # 全部车道的总排队长度
    plot_lines(
        {"Queue": Queue(OUT / "queue.out.xml").total()},
        OUT / "queue.png",
        title="Total queue length",
        ylabel="Queue length (m)",
    )

    # 各方向每分钟出发的车辆数 (两个方向的路线合并)
    routes = Routes(OUT / "vehroute.out.xml")
    plot_lines(
        {
            "North-south": routes.departures("gsndj_s4 gsndj_s5", "gsndj_n7 gsndj_n6"),
            "West-east": routes.departures("29257863#2 29257863#5", "161701303#7.248 161701303#10"),
        },
        OUT / "departures.png",
        title="Departures per minute",
        xlabel="Depart time (s)",
        ylabel="Vehicles",
    )

    # 信号灯每个周期的相位占比
    cycles = TLSProgram(OUT / "SaveTLSProgram_htddj_gsndj.out.xml").cycles("htddj_gsndj")
    plot_phase_shares(cycles, OUT / "phase_shares.png", title="htddj_gsndj: phase duration share per cycle")
    print("figures:", *sorted(p.name for p in OUT.glob("*.png")))
