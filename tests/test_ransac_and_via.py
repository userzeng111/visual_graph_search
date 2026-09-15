"""RANSAC 地面与多中间点规划测试。"""

from __future__ import annotations

import os
import tempfile
import unittest

import numpy as np

from pcd_nav.pcd_loader import (
    filter_relative_obstacles,
    ransac_ground_plane,
)
from pcd_nav.grid_astar import plan_grid_astar
from pcd_nav.costmap import build_costmap
from pcd_nav.types import Costmap2D, PipelineConfig
from pcd_nav.pipeline import run_pipeline


class RansacGroundTests(unittest.TestCase):
    def _tilted_ground_cloud(self) -> np.ndarray:
        rng = np.random.default_rng(0)
        xs = rng.uniform(0, 20, size=4000)
        ys = rng.uniform(0, 20, size=4000)
        zs = 0.05 * xs + 0.02 * ys + rng.normal(0, 0.02, size=4000)
        ground = np.stack([xs, ys, zs], axis=1)
        # 近地障碍柱
        obs = []
        for cx, cy in [(5, 5), (12, 8), (18, 15)]:
            ox = cx + rng.normal(0, 0.05, size=200)
            oy = cy + rng.normal(0, 0.05, size=200)
            oz = zs.min() + rng.uniform(0.3, 1.5, size=200) + 0.05 * cx + 0.02 * cy
            obs.append(np.stack([ox, oy, oz], axis=1))
        # 悬空树冠
        can = np.stack(
            [
                rng.uniform(0, 20, size=1500),
                rng.uniform(0, 20, size=1500),
                zs.min() + rng.uniform(4, 8, size=1500),
            ],
            axis=1,
        )
        return np.concatenate([ground, *obs, can], axis=0)

    def test_ransac_recovers_tilted_ground(self):
        pts = self._tilted_ground_cloud()
        a, b, c, ratio = ransac_ground_plane(pts, iterations=300, inlier_threshold=0.15)
        self.assertGreater(ratio, 0.3)
        # 真实 a≈0.05, b≈0.02
        self.assertLess(abs(a - 0.05), 0.03)
        self.assertLess(abs(b - 0.02), 0.03)

    def test_relative_filter_keeps_trunks_drops_canopy(self):
        pts = self._tilted_ground_cloud()
        a, b, c, _ = ransac_ground_plane(pts, iterations=200, inlier_threshold=0.15)
        filt = filter_relative_obstacles(pts, (a, b, c), rel_min=0.25, rel_max=1.8)
        self.assertGreater(len(filt), 100)
        # 树冠 rel>4 应被滤掉
        g = a * filt[:, 0] + b * filt[:, 1] + c
        self.assertTrue(np.all(filt[:, 2] - g <= 1.8 + 1e-6))


class MultiViaGridTests(unittest.TestCase):
    def test_three_segment_path_on_corridor(self):
        # 空地图上 start-mid-goal 三段直线可拼
        arr = np.zeros((80, 80), dtype=np.uint8)
        cm = Costmap2D(occupancy=arr, inflated=arr.copy(), origin=(0, 0), resolution=0.1)
        chain = [(1.0, 1.0), (4.0, 4.0), (7.0, 1.0)]
        full = []
        for i in range(len(chain) - 1):
            seg = plan_grid_astar(cm, chain[i], chain[i + 1], use_inflated=True)
            self.assertTrue(seg, f"段 {i} 失败")
            if full:
                seg = seg[1:]
            full.extend(seg)
        self.assertGreater(len(full), 5)
        self.assertLess(np.hypot(full[0][0] - 1.0, full[0][1] - 1.0), 0.2)
        self.assertLess(np.hypot(full[-1][0] - 7.0, full[-1][1] - 1.0), 0.2)


class VoxelGroundPlaneTests(unittest.TestCase):
    def test_voxel_candidates_fit_xy_plane(self):
        from pcd_nav.pcd_loader import estimate_local_ground_plane

        rng = np.random.default_rng(1)
        xs = rng.uniform(0, 20, size=5000)
        ys = rng.uniform(0, 20, size=5000)
        zs = 0.04 * xs - 0.01 * ys + rng.normal(0, 0.02, size=5000)
        ground = np.stack([xs, ys, zs], axis=1)
        obs = np.stack(
            [
                rng.uniform(8, 8.5, size=200),
                rng.uniform(8, 8.5, size=200),
                zs.min() + rng.uniform(1.0, 3.0, size=200),
            ],
            axis=1,
        )
        pts = np.concatenate([ground, obs], axis=0)
        info = estimate_local_ground_plane(pts, voxel_xy=2.0, low_percentile=15.0)
        a, b, _c = info["plane"]
        self.assertGreater(info["inlier_ratio"], 0.4)
        self.assertLess(abs(a - 0.04), 0.02)
        self.assertLess(abs(b - (-0.01)), 0.02)


if __name__ == "__main__":
    unittest.main()
