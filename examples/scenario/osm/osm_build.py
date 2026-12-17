"""
由 OSM 生成 SUMO 场景, 只需调用 osm_to_sumo. 依次生成:
    berlin.net.xml   路网
    berlin.poly.xml  地物 (建筑带高度等标签)
输出到 _outputs/ (不覆盖 examples/sample_scenes).
"""

from pathlib import Path

from tshub.scenario.osm import osm_to_sumo

HERE = Path(__file__).resolve().parent

if __name__ == "__main__":
    osm_file = HERE.parents[1] / "sample_scenes/osm_berlin/network/berlin.osm"

    files = osm_to_sumo(osm_file, HERE / "_outputs/berlin")
    print(files.net_file, files.poly_file, sep="\n")

    # 常用参数:
    #   net_typemap=["net", "net_ground_only"]       去掉高架/快速路, 只留地面道路
    #   poly_typemap=["poly", "poly_buildings_only"] 只保留建筑和设施
    #   driving_side="left"                          靠左行驶的城市 (香港、英国、日本 ...)
    #   polygons=False                               只生成路网
    # 内置 typemap 短名见 tshub.scenario.osm.builtin_typemaps()
    osm_to_sumo(
        osm_file,
        HERE / "_outputs/berlin_ground_buildings",
        net_typemap=["net", "net_ground_only"],
        poly_typemap=["poly", "poly_buildings_only"],
    )
