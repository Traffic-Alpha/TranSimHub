"""
@Author: WANG Maonan
@Date: 2023-09-25 15:01:48
@Description: 由 OSM 文件生成 SUMO 场景. 使用时只需调用 osm_to_sumo, 依次完成:

    1. xxx.osm ──netconvert (net typemap)──────────▶ xxx.net.xml    道路/车道/路口/信号灯
    2. xxx.osm ──polyconvert (poly typemap, 需要路网)▶ xxx.poly.xml   建筑/绿地/水域, 回填建筑高度等标签

    files = osm_to_sumo("berlin.osm", "./berlin/")    # files.net_file / files.poly_file

build_network / build_polygons 是其中的单个步骤, 一般不需要单独调用.
typemap 的选择与叠加见 typemaps.py; netconvert 的默认参数见下面的 NETCONVERT_OPTIONS (每项都有说明).
每次转换会同时保存 SUMO 配置文件 (xxx.netccfg / xxx.polycfg), 记录用到的全部参数,
之后可以用 `netconvert -c xxx.netccfg` 原样重做.

参考: https://sumo.dlr.de/docs/Networks/Import/OpenStreetMap.html , https://sumo.dlr.de/docs/polyconvert.html
@LastEditTime: 2026-11-08
"""

import logging
import subprocess
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import sumolib

from tshub.scenario.osm.poly_tags import enrich_poly_with_osm_tags, prepare_osm_for_polyconvert
from tshub.scenario.osm.typemaps import Typemap, typemap_file

logger = logging.getLogger(__name__)

PathLike = str | Path
DrivingSide = Literal["left", "right"]

# netconvert 读取 OSM 时的默认参数
NETCONVERT_OPTIONS = (
    "--keep-edges.by-vclass",
    "passenger",  # 只保留小汽车能走的道路 (人行道由 typemap 的 sidewalkWidth 加在道路上)
    "--default.lanenumber",
    "3",  # typemap 中没有车道数的道路默认 3 车道
    "--geometry.remove",  # 去掉只用于描述形状的节点, 合并成一条路段
    "--roundabouts.guess",  # 识别环岛, 设置环岛内优先
    "--ramps.guess",  # 识别匝道, 补上加速/减速车道
    "--junctions.join",  # 把距离很近的多个节点 (例如双向分隔道路的路口) 合成一个路口
    "--tls.discard-simple",
    "--tls.join",  # 去掉不在真正路口的信号灯; 合并相邻的信号灯
    "--tls.guess",
    "--tls.guess-signals",
    "--tls.guess.threshold",
    "12",  # 推测 OSM 中没有标注的信号灯
    "--tls.green.time",
    "30",  # 推测出的信号灯绿灯时长 (s)
    "--tls.layout",
    "incoming",  # 每个进口道一个相位 (轮流放行)
    "--no-turnarounds",
    "true",  # 不生成掉头连接
    "--junctions.corner-detail",
    "5",  # 路口轮廓圆角的点数
    # 路口内部车道 (转弯轨迹) 的折线点数, netconvert 默认 5, 一个转弯只有 4 段直线, 车辆航向 (前后保险杠连线)
    # 在折点处跳变, 转弯时车尾看起来横向滑动. 改为 20 后折角约 4 度; 只改变路口内部车道, 普通车道和路口轮廓不变.
    "--junctions.internal-link-detail",
    "20",
    "--output.street-names",
    "true",  # 路段保留道路名
    "--output.original-names",  # 车道保留 origId (OSM way id), 便于对照原始 OSM
)


@dataclass
class SumoNetworkFiles:
    """osm_to_sumo 生成的文件 (没有生成的为 None)."""

    net_file: Path
    poly_file: Path | None


def _run(binary: str, options: Sequence, config: Path, cwd: Path) -> None:
    """先保存配置文件 (--save-configuration 只写配置不运行), 再按配置运行; 返回码非 0 时报错."""
    for command in (
        [binary, *map(str, options), "--save-configuration", str(config)],
        [binary, "-c", str(config)],
    ):
        result = subprocess.run(
            command, cwd=cwd, capture_output=True, text=True, encoding="utf-8", errors="replace"
        )
        if result.returncode != 0:
            raise RuntimeError(f"SIM: {Path(binary).name} 失败:\n{result.stdout}\n{result.stderr}")
    warnings = (result.stdout + result.stderr).count("Warning")
    logger.info(f"SIM: {Path(binary).name} 完成 ({warnings} 条警告), 配置见 {config}.")


def build_network(
    osm_file: PathLike,
    net_file: PathLike,
    typemap: Typemap = None,
    driving_side: DrivingSide = "right",
    options: Sequence = NETCONVERT_OPTIONS,
    extra_options: Sequence = (),
) -> Path:
    """netconvert: OSM -> *.net.xml.

    Args:
        typemap: 路网 typemap, 内置短名/文件/列表 (见 typemaps.py), None 时为完整的 'net'.
        driving_side: 'right' 靠右行驶 (默认), 'left' 靠左 (例如香港、英国、日本).
        options: netconvert 参数, 默认 NETCONVERT_OPTIONS.
        extra_options: 追加的参数 (同名参数以后者为准), 例如 ['--tls.green.time', '40'].
    """
    if driving_side not in ("left", "right"):
        raise ValueError("SIM: driving_side 只能是 'left' 或 'right'.")
    osm_file, net_file = Path(osm_file).resolve(), Path(net_file).resolve()
    net_file.parent.mkdir(parents=True, exist_ok=True)
    stem = net_file.name.removesuffix(".net.xml")
    typemap = typemap_file(typemap, "net", net_file.parent / f"{stem}.merged.net.typ.xml")
    _run(
        sumolib.checkBinary("netconvert"),
        [
            "--osm-files",
            osm_file,
            "-t",
            typemap,
            "-o",
            net_file,
            "--lefthand",
            str(driving_side == "left").lower(),
            *options,
            *extra_options,
        ],
        net_file.parent / f"{stem}.netccfg",
        net_file.parent,
    )
    return net_file


def build_polygons(
    osm_file: PathLike,
    net_file: PathLike,
    poly_file: PathLike,
    typemap: Typemap = None,
) -> Path:
    """polyconvert: OSM -> *.poly.xml (需要路网把经纬度投影到同一坐标系), 并回填建筑标签.

    Args:
        typemap: 地物 typemap, 内置短名/文件/列表 (见 typemaps.py), None 时为完整的 'poly'.
    """
    osm_file, net_file, poly_file = (Path(p).resolve() for p in (osm_file, net_file, poly_file))
    poly_file.parent.mkdir(parents=True, exist_ok=True)
    stem = poly_file.name.removesuffix(".poly.xml")
    # 只有 building:part 的闭合 way 补上 building=yes 后再转换 (临时副本, 原文件不变)
    temp_source = poly_file.parent / f"{stem}.polyconvert.osm"
    polycfg = poly_file.parent / f"{stem}.polycfg"
    patched = prepare_osm_for_polyconvert(osm_file, temp_source)
    source = temp_source if patched else osm_file
    try:
        binary = sumolib.checkBinary("polyconvert")
        typemap = typemap_file(typemap, "poly", poly_file.parent / f"{stem}.merged.poly.typ.xml")
        common_options = [
            "-n",
            net_file,
            "--type-file",
            typemap,
            "-o",
            poly_file,
            "--discard",
            "true",  # 丢掉 typemap 中没有的地物
            "--osm.merge-relations",
            "1",  # 把 multipolygon relation 的外环拼成完整的多边形
        ]
        _run(binary, ["--osm-files", source, *common_options], polycfg, poly_file.parent)
    finally:
        if patched and temp_source.exists():
            temp_source.unlink()  # 临时副本
    if patched:
        # 重写 polycfg 指向原始 osm_file, 避免保存的配置文件引用已删除的临时文件
        rewrite = subprocess.run(
            [
                binary,
                "--osm-files",
                str(osm_file),
                *map(str, common_options),
                "--save-configuration",
                str(polycfg),
            ],
            cwd=poly_file.parent,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        if rewrite.returncode != 0:
            logger.warning(f"SIM: 更新 {polycfg} 失败:\n{rewrite.stdout}\n{rewrite.stderr}")
    enriched = enrich_poly_with_osm_tags(poly_file, osm_file)
    logger.info(f"SIM: 补上 building 标签 {patched} 个, 回填建筑标签参数 {enriched} 个.")
    return poly_file


def osm_to_sumo(
    osm_file: PathLike,
    output_directory: PathLike,
    net_typemap: Typemap = None,
    poly_typemap: Typemap = None,
    driving_side: DrivingSide = "right",
    polygons: bool = True,
    extra_netconvert_options: Sequence = (),
) -> SumoNetworkFiles:
    """OSM -> SUMO 场景, 依次生成 {name}.net.xml, {name}.poly.xml (name 为 OSM 文件名),
    全部写到 output_directory.

    Args:
        net_typemap / poly_typemap: 保留哪些道路/地物, 例如 ["net", "net_ground_only"] (去掉高架和快速路),
            ["poly", "poly_buildings_only"] (只留建筑). None 为完整版. 见 typemaps.py.
        driving_side: 'right' 靠右行驶 (默认), 'left' 靠左 (例如香港、英国、日本).
        polygons: False 时不生成地物.
        extra_netconvert_options: 追加的 netconvert 参数, 例如 ['--tls.green.time', '40'].
    """
    osm_file = Path(osm_file)
    output_directory = Path(output_directory)
    name = osm_file.stem
    net_file = build_network(
        osm_file,
        output_directory / f"{name}.net.xml",
        net_typemap,
        driving_side,
        extra_options=extra_netconvert_options,
    )
    poly_file = None
    if polygons:
        poly_file = build_polygons(osm_file, net_file, output_directory / f"{name}.poly.xml", poly_typemap)
    return SumoNetworkFiles(net_file, poly_file)
