"""
@Author: WANG Maonan
@Date: 2023-09-25 15:01:48
@Description: OSM -> SUMO 的 typemap (类型对照表): 选择和合并.

typemap 把 OSM 的标签翻译成 SUMO 的类型, 分成互不相干的两条线:
    + 路网: netconvert 用 net typemap, 决定哪些 highway=* 变成道路、几条车道、限速、是否有人行道;
    + 地物: polyconvert 用 poly typemap, 决定哪些 building / landuse / water ... 变成多边形.
建筑物属于地物, 与路网 typemap 无关.

osm_types/ 下的文件分两层:
    + osm_types/net.typ.xml, poly.typ.xml: 完整的基础表, 可以单独使用, 默认就用它们
      (对应 SUMO 自带的 osmNetconvert / osmPolyconvert);
    + osm_types/layers/*.typ.xml: 叠加补丁, 不能单独使用, 只写"在基础表上改什么":
      - net_ground_only:      丢掉 motorway/trunk (高架、快速路), 只留地面道路;
      - net_pedestrian:       给主要道路加人行道 (sidewalkWidth);
      - net_bicycle:          给道路加自行车道;
      - poly_buildings_only:  丢掉 water/forest/landuse 等, 只留建筑和设施.

传入列表即按顺序叠加, 后面的文件覆盖前面同 id 的 type 的同名属性, 其余属性保留:
    ["net", "net_ground_only"]  ->  motorway 仍是 base 中的车道数和限速, 只是多了 discard="true", 被丢掉.
列表项可以是内置短名 (osm_types/ 或 osm_types/layers/ 下的文件名, 不含 .typ.xml), 也可以是文件路径.

polyconvert 的 --type-file 只接受一个文件, 所以多个 typemap 在这里先合并成一个文件再交给工具.
@LastEditTime: 2026-11-08
"""

import xml.etree.ElementTree as ET
from collections.abc import Sequence
from pathlib import Path

TYPES_DIR = Path(__file__).resolve().parent / "osm_types"
Typemap = str | Path | Sequence[str | Path] | None


def builtin_typemaps() -> list[str]:
    """全部内置短名, 例如 ['net', 'poly', 'net_ground_only', ...]."""
    files = sorted(TYPES_DIR.glob("*.typ.xml")) + sorted(TYPES_DIR.glob("layers/*.typ.xml"))
    return [f.name.removesuffix(".typ.xml") for f in files]


def resolve_typemaps(value: Typemap, default: str) -> list[Path]:
    """把 typemap 参数解析成按顺序的文件路径列表.

    Args:
        value: None (使用 default) / 一个短名或路径 / 它们的列表.
        default: 缺省的内置短名, 'net' 或 'poly'.
    """
    if value is None:
        value = [default]
    elif isinstance(value, (str, Path)):
        value = [value]
    paths = []
    for item in value:
        if Path(item).is_file():  # 自备的文件; 转成绝对路径, 因为工具在输出目录中运行
            paths.append(Path(item).resolve())
            continue
        for candidate in (TYPES_DIR / f"{item}.typ.xml", TYPES_DIR / "layers" / f"{item}.typ.xml"):
            if candidate.is_file():
                paths.append(candidate)
                break
        else:
            raise FileNotFoundError(
                f"SIM: 无法解析 typemap '{item}': 不是已存在的文件, 也不是内置短名 {builtin_typemaps()}."
            )
    return paths


def merge_typemaps(paths: Sequence[Path], merged_path: Path | None = None) -> Path:
    """多个 typemap 合并成一个文件 (以 type id 为键, 后者覆盖前者的同名属性, 新 id 追加在后).

    只有一个文件时直接返回它, 不生成新文件.
    """
    paths = [Path(p) for p in paths]
    if not paths:
        raise ValueError("SIM: paths 不能为空.")
    if len(paths) == 1:
        return paths[0]
    if merged_path is None:
        raise ValueError("SIM: 合并多个 typemap 需要指定 merged_path.")
    merged_path = Path(merged_path)
    merged_path.parent.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(paths[0])
    root = tree.getroot()
    index = {child.get("id"): child for child in root if child.get("id") is not None}
    for path in paths[1:]:
        other_root = ET.parse(path).getroot()
        if other_root.tag != root.tag:
            raise ValueError(
                f"SIM: typemap 根标签不一致: {paths[0]} 为 <{root.tag}>, {path} 为 <{other_root.tag}>."
            )
        for child in other_root:
            type_id = child.get("id")
            if type_id is None:
                continue
            if type_id in index:
                target = index[type_id]
                if "allow" in child.attrib and "disallow" not in child.attrib:
                    target.attrib.pop("disallow", None)
                elif "disallow" in child.attrib and "allow" not in child.attrib:
                    target.attrib.pop("allow", None)
                target.attrib.update(child.attrib)  # 属性级覆盖, 保留其余属性
            else:
                root.append(child)
                index[type_id] = child
    tree.write(merged_path, encoding="utf-8", xml_declaration=True)
    return merged_path


def typemap_file(value: Typemap, default: str, merged_path: Path) -> Path:
    """resolve + merge: 返回交给 netconvert / polyconvert 的单个 typemap 文件."""
    return merge_typemaps(resolve_typemaps(value, default), merged_path)
