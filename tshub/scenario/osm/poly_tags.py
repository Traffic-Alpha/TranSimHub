"""
@Author: WANG Maonan
@Date: 2026-11-07
@Description: 地物 (poly) 转换前后对 OSM 建筑标签的两处补充, 由 build.build_polygons 自动调用.
+ 转换前 prepare_osm_for_polyconvert: 部分 SUMO 版本的 polyconvert 会忽略只有 building:part 标签的闭合 way,
  在临时副本中给它们补上 building=yes, 让建筑的各个部分都能转出来;
+ 转换后 enrich_poly_with_osm_tags: polyconvert 只保留轮廓和类型, 丢掉 building:levels / height 等标签,
  这里按 poly id 找回原 OSM 元素, 把选定的标签写成 <param>;
  同时去掉地下建筑 (例如地铁站: location=underground, 或 layer<0 且 building:levels=0), 它们的轮廓
  常常横跨道路.
@LastEditTime: 2026-11-08
"""

import logging
import xml.etree.ElementTree as ET
from pathlib import Path

logger = logging.getLogger(__name__)

OSM_TAGS_TO_PRESERVE = (
    # Building geometry / height semantics.
    "building",
    "building:part",
    "building:levels",
    "building:height",
    "height",
    "min_height",
    "building:min_level",
    "roof:shape",
    "roof:levels",
    "roof:height",
    # Common useful metadata. addr:* is handled by prefix below.
    "name",
    "name:en",
    "name:zh",
    "amenity",
    "shop",
    "man_made",
    "historic",
)

OSM_TAG_PREFIXES_TO_PRESERVE = ("addr:",)
_FALSE_TAG_VALUES = {"", "no", "false", "0"}


def _is_building_tags(tags: dict[str, str]) -> bool:
    """判断 OSM 标签是否属于建筑或建筑分体 (忽略 building=no / building:part=no 等否定值)."""
    building = (tags.get("building") or "").strip().lower()
    if building and building not in _FALSE_TAG_VALUES:
        return True
    part = (tags.get("building:part") or "").strip().lower()
    return bool(part and part not in _FALSE_TAG_VALUES)


def _osm_tags_by_element_id(osm_file: Path) -> dict[str, dict[str, str]]:
    """Read OSM way/relation tags keyed by element id.

    polyconvert keeps source ids in generated poly ids in the common cases
    (``123``, ``123#1``, ``way_123``, ``rel_123``).  Prefixed keys avoid
    way/relation id collisions; bare keys fall back safely and prefer
    building-like elements when a way and relation share the same numeric id.
    """
    root = ET.parse(osm_file).getroot()
    tags_by_id: dict[str, dict[str, str]] = {}
    for elem_name, prefix in (("way", "way"), ("relation", "rel")):
        for elem in root.iter(elem_name):
            elem_id = elem.get("id")
            if not elem_id:
                continue
            tags = {
                tag.get("k"): tag.get("v")
                for tag in elem.findall("tag")
                if tag.get("k") and tag.get("v") is not None
            }
            if not tags:
                continue
            bare_id = str(elem_id)
            if bare_id not in tags_by_id or (
                not _is_building_tags(tags_by_id[bare_id]) and _is_building_tags(tags)
            ):
                tags_by_id[bare_id] = tags
            tags_by_id[f"{prefix}_{elem_id}"] = tags
            if elem_name == "relation":
                tags_by_id[f"relation_{elem_id}"] = tags
    return tags_by_id


def prepare_osm_for_polyconvert(osm_file: str | Path, output_osm: str | Path) -> int:
    """Create a polyconvert input that keeps closed ``building:part`` ways.

    SUMO polyconvert ignores ways that only have ``building:part`` in some
    versions.  For polygon conversion only, add ``building=yes`` to those closed
    ways so the official converter keeps their footprint.  The original
    ``building:part`` tag is left intact and later preserved as a poly param.

    Returns the number of ways patched in the generated copy.
    """
    osm_file = Path(osm_file)
    output_osm = Path(output_osm)
    tree = ET.parse(osm_file)
    changed = 0

    for way in tree.getroot().iter("way"):
        refs = [nd.get("ref") for nd in way.findall("nd") if nd.get("ref")]
        if len(refs) < 4 or refs[0] != refs[-1]:
            continue
        tags = {tag.get("k"): tag for tag in way.findall("tag") if tag.get("k")}
        bp_tag = tags.get("building:part")
        bp_value = (bp_tag.get("v") or "").strip().lower() if bp_tag is not None else ""
        if bp_tag is not None and bp_value not in _FALSE_TAG_VALUES and "building" not in tags:
            ET.SubElement(way, "tag", {"k": "building", "v": "yes"})
            changed += 1

    if changed:
        output_osm.parent.mkdir(parents=True, exist_ok=True)
        ET.indent(tree, space="  ")
        tree.write(output_osm, encoding="utf-8", xml_declaration=True)
    return changed


def poly_id_candidates(poly_id: str) -> list[str]:
    """poly id 可能对应的 OSM 元素 id: polyconvert 的 id 形如 123, 123#1 (同一元素的第 2 个多边形), way_123, rel_123."""
    if not poly_id:
        return []
    base_id = str(poly_id).split("#", 1)[0]
    candidates = [str(poly_id), base_id]
    for prefix in ("way_", "rel_", "relation_"):
        if base_id.startswith(prefix):
            candidates.append(base_id[len(prefix) :])
    return list(dict.fromkeys(candidates))


def _selected_osm_tags(tags: dict[str, str]) -> dict[str, str]:
    selected = {}
    for key, value in tags.items():
        if key in OSM_TAGS_TO_PRESERVE or any(
            key.startswith(prefix) for prefix in OSM_TAG_PREFIXES_TO_PRESERVE
        ):
            selected[key] = value
    return selected


def _is_underground(tags: dict[str, str]) -> bool:
    """OSM 中完全在地下的建筑: location=underground, 或 layer 为负且地上层数为 0."""
    if tags.get("location") == "underground":
        return True
    try:
        return float(tags.get("layer", 0)) < 0 and float(tags.get("building:levels", 1)) == 0
    except ValueError:
        return False


def _set_param(poly, key: str, value: str) -> bool:
    for param in poly.findall("param"):
        if param.get("key") == key:
            if param.get("value") == value:
                return False
            param.set("value", value)
            return True
    ET.SubElement(poly, "param", {"key": key, "value": value})
    return True


def enrich_poly_with_osm_tags(poly_file: str | Path, osm_file: str | Path) -> int:
    """Add selected source OSM tags back to generated building polygons.

    SUMO polyconvert converts the footprint/type but normally drops tags such as
    ``building:levels``. We preserve those tags
    as SUMO ``<param>`` elements.  Underground buildings
    (see ``_is_underground``) are removed.

    Returns the number of params written plus polygons removed.
    """
    poly_file = Path(poly_file)
    osm_file = Path(osm_file)
    tags_by_id = _osm_tags_by_element_id(osm_file)
    tree = ET.parse(poly_file)
    changed, underground = 0, []

    root = tree.getroot()
    for poly in root.findall("poly"):
        tags = None
        for candidate in poly_id_candidates(poly.get("id")):
            tags = tags_by_id.get(candidate)
            if tags:
                break
        if not tags:
            continue
        poly_type = poly.get("type") or ""
        if poly_type != "building" and not poly_type.startswith("building.") and not _is_building_tags(tags):
            continue
        if _is_underground(tags):
            underground.append(poly)
            continue

        for key, value in _selected_osm_tags(tags).items():
            if _set_param(poly, key, value):
                changed += 1

    for poly in underground:
        root.remove(poly)
    if underground:
        logger.info(f"SIM: 去掉地下建筑 {len(underground)} 个: {[p.get('id') for p in underground][:10]}")
    changed += len(underground)
    if changed:
        ET.indent(tree, space="  ")
        tree.write(poly_file, encoding="utf-8", xml_declaration=True)
    return changed
