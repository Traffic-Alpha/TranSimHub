"""
@Author: WANG Maonan
@Date: 2026-08-12 10:00:00
@Description: 静态路网 (tshub.scenario.network.RoadNetwork) 的车道几何.
车道几何必须用 sumolib 直接给出的中心线/宽度, 不能从边界多边形反推
(line2boundary 会合并共线点, 曾经据此反推中心线, 在真实 OSM 路网上有 9% 的车道错位, 宽度最大错到 255 m).
原先在中观大屏 payload 的测试中 (tshub.visualization 已删除), 这里只保留与路网有关的部分.
@LastEditTime: 2026-11-12
"""

import math
import unittest

import sumolib
from shapely.geometry import LineString, Polygon

from tests import JUNCTION
from tshub.scenario.network import RoadNetwork

NET_FILE = str(JUNCTION.root / "network/single_junction.net.xml")


class TestLaneGeometry(unittest.TestCase):
    """车道几何必须与 sumolib 的真值逐点一致."""

    @classmethod
    def setUpClass(cls):
        cls.network = RoadNetwork(NET_FILE)
        cls.net = sumolib.net.readNet(NET_FILE)

    def test_keeps_centerline_and_width(self):
        """RoadNetwork 必须把中心线与宽度存下来: 边界多边形是不可逆的, 不能事后反推."""
        self.assertTrue(self.network.lanes)
        for lane_id, info in self.network.lanes.items():
            truth = self.net.getLane(lane_id)
            self.assertAlmostEqual(info.width, truth.getWidth(), places=6, msg=lane_id)
            self.assertAlmostEqual(info.max_speed, truth.getSpeed(), places=6, msg=lane_id)
            self.assertEqual(len(info.shape), len(truth.getShape()), msg=lane_id)
            for got, want in zip(info.shape, truth.getShape()):
                self.assertLess(math.dist(got, want), 1e-6, msg=lane_id)

    def test_lane_polygon_has_lane_width(self):
        """边界多边形由中心线和宽度生成: 面积 ≈ 长度 × 宽度 (折线拐角处略有出入)"""

        for lane_id, info in self.network.lanes.items():
            polygon = Polygon(self.network.lane_polygon(lane_id))
            length = LineString(info.shape).length
            self.assertAlmostEqual(polygon.area / length, info.width, delta=0.05 * info.width, msg=lane_id)

    def test_edges_list_their_lanes_in_order(self):
        for edge_id, edge in self.network.edges.items():
            self.assertEqual(edge.lane_ids, [lane.getID() for lane in self.net.getEdge(edge_id).getLanes()])
            self.assertEqual(
                [self.network.lanes[k].index for k in edge.lane_ids], list(range(len(edge.lane_ids)))
            )


if __name__ == "__main__":
    unittest.main()
