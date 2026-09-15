"""costmap 单元测试。"""

from __future__ import annotations

import unittest

import numpy as np

from pcd_nav.costmap import (
    build_costmap,
    costmap_from_config,
    inflate_occupancy,
    make_corridor_points,
)
from pcd_nav.types import PipelineConfig, VehicleSpec


class InflateOccupancyTests(unittest.TestCase):
    def test_radius_zero_returns_copy(self):
        occ = np.array([[0, 1], [0, 0]], dtype=np.uint8)
        out = inflate_occupancy(occ, 0)
        np.testing.assert_array_equal(out, occ)

    def test_single_pixel_inflates_as_disk(self):
        """半径 1 的圆形核应点亮 4 邻域（不含对角）。"""
        occ = np.zeros((5, 5), dtype=np.uint8)
        occ[2, 2] = 1
        out = inflate_occupancy(occ, 1)
        # 中心与十字邻域
        self.assertEqual(out[2, 2], 1)
        self.assertEqual(out[1, 2], 1)
        self.assertEqual(out[3, 2], 1)
        self.assertEqual(out[2, 1], 1)
        self.assertEqual(out[2, 3], 1)
        # 对角不在半径 1 圆内
        self.assertEqual(out[1, 1], 0)
        self.assertEqual(out[1, 3], 0)
        self.assertEqual(out[3, 1], 0)
        self.assertEqual(out[3, 3], 0)

    def test_radius_2_inflates_further(self):
        occ = np.zeros((7, 7), dtype=np.uint8)
        occ[3, 3] = 1
        out = inflate_occupancy(occ, 2)
        # 半径 2 圆内：距离 sqrt(1+1)≈1.41 < 2，对角应被点亮
        self.assertEqual(out[2, 2], 1)
        # 距离 2 的轴向点
        self.assertEqual(out[1, 3], 1)
        # 距离 sqrt(4+4)≈2.83 > 2，不应点亮
        self.assertEqual(out[1, 1], 0)

    def test_invalid_shape_raises(self):
        with self.assertRaises(ValueError):
            inflate_occupancy(np.zeros(3, dtype=np.uint8), 1)


class BuildCostmapTests(unittest.TestCase):
    def _corridor(self) -> np.ndarray:
        # 走廊宽 1.0m，两墙在 y=±0.5，长 4m，分辨率 0.1
        return make_corridor_points(
            corridor_width=1.0,
            corridor_length=4.0,
            wall_thickness=0.15,
            point_spacing=0.05,
            height_min=0.0,
            height_max=1.0,
        )

    def test_build_costmap_shape_and_origin(self):
        pts = self._corridor()
        cm = build_costmap(pts, resolution=0.1, min_points_per_cell=1)

        # origin 应比点云 min 外扩 1 格
        self.assertAlmostEqual(cm.origin[0], pts[:, 0].min() - 0.1, places=6)
        self.assertAlmostEqual(cm.origin[1], pts[:, 1].min() - 0.1, places=6)

        # shape 覆盖点云范围并留有外扩格
        self.assertGreater(cm.height, 1)
        self.assertGreater(cm.width, 1)
        self.assertEqual(cm.occupancy.shape, cm.inflated.shape)
        self.assertEqual(cm.occupancy.dtype, np.uint8)

        # 走廊中间应有空闲格
        free_ratio = cm.free_ratio(use_inflated=False)
        self.assertGreater(free_ratio, 0.3)
        self.assertLess(free_ratio, 1.0)

        # 占据比例应大致对应两面墙（走廊总宽约 1.3m，墙厚约 0.15*2）
        occ_ratio = 1.0 - free_ratio
        self.assertGreater(occ_ratio, 0.05)
        self.assertLess(occ_ratio, 0.5)

    def test_inflation_blocks_or_narrows_corridor(self):
        """膨胀半径足够大时，走廊中部通道应被堵死。"""
        pts = self._corridor()
        cm_free = build_costmap(pts, resolution=0.1, inflation_radius=None)
        # 走廊宽 1.0m → 半宽 0.5m；膨胀半径 0.55m 应堵死通道
        cm_infl = build_costmap(pts, resolution=0.1, inflation_radius=0.55)

        free_before = cm_free.free_ratio(use_inflated=True)
        free_after = cm_infl.free_ratio(use_inflated=True)
        self.assertGreater(free_before, free_after)

        # 在走廊中线上扫描，膨胀后应全部被占据（通道被堵死）
        mid_y = 0.0
        col_free_flags = []
        for x in np.arange(1.0, 3.0, 0.1):
            r, c = cm_infl.world_to_cell(float(x), mid_y)
            if cm_infl.in_bounds(r, c):
                col_free_flags.append(int(cm_infl.inflated[r, c]) == 0)

        # 通道应被完全堵死
        free_count = sum(col_free_flags)
        self.assertEqual(free_count, 0)

    def test_min_points_per_cell_threshold(self):
        """单点落在格内时，阈值 2 不应判占据。"""
        pts = np.array([[0.05, 0.05, 0.5]], dtype=np.float64)
        # 关闭开运算，避免单格占据被形态学滤除
        cm1 = build_costmap(
            pts, resolution=0.1, min_points_per_cell=1, opening_radius_cells=0
        )
        cm2 = build_costmap(
            pts, resolution=0.1, min_points_per_cell=2, opening_radius_cells=0
        )
        self.assertEqual(int(cm1.occupancy.sum()), 1)
        self.assertEqual(int(cm2.occupancy.sum()), 0)

    def test_empty_points(self):
        cm = build_costmap(np.zeros((0, 3)), resolution=0.1)
        self.assertEqual(cm.shape, (1, 1))
        self.assertEqual(int(cm.occupancy.sum()), 0)
        self.assertEqual(cm.origin, (0.0, 0.0))

    def test_invalid_resolution_raises(self):
        with self.assertRaises(ValueError):
            build_costmap(np.zeros((1, 3)), resolution=0.0)

    def test_world_cell_roundtrip(self):
        pts = self._corridor()
        cm = build_costmap(pts, resolution=0.1, opening_radius_cells=0)
        # 取一个已知点，投影后 cell 应占据
        x, y, _ = pts[0]
        r, c = cm.world_to_cell(float(x), float(y))
        self.assertTrue(cm.in_bounds(r, c))
        self.assertEqual(int(cm.occupancy[r, c]), 1)


class CostmapFromConfigTests(unittest.TestCase):
    def test_costmap_from_config_applies_vehicle_inflation(self):
        pts = make_corridor_points(
            corridor_width=1.0,
            corridor_length=3.0,
            wall_thickness=0.15,
            point_spacing=0.05,
        )
        cfg = PipelineConfig(
            resolution=0.1,
            min_points_per_cell=1,
            inflate=True,
            vehicle=VehicleSpec(width=1.0, safety_margin=0.2),
        )
        cm = costmap_from_config(pts, cfg)
        # 膨胀半径 = 0.5 + 0.2 = 0.7m → 通道必被堵死
        self.assertLess(cm.free_ratio(use_inflated=True), 0.5)
        # inflated 至少与 occupancy 占据一样多
        self.assertGreaterEqual(int(cm.inflated.sum()), int(cm.occupancy.sum()))

    def test_costmap_from_config_inflate_false(self):
        pts = make_corridor_points(corridor_length=2.0)
        cfg = PipelineConfig(resolution=0.1, inflate=False)
        cm = costmap_from_config(pts, cfg)
        np.testing.assert_array_equal(cm.inflated, cm.occupancy)


if __name__ == "__main__":
    unittest.main()
