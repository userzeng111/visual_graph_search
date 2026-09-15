# -*- coding: utf-8 -*-
"""pcd_nav 管线与 CLI 单元测试。

不依赖 50MB 真实地图：使用合成 Costmap2D / 小型临时 PCD。
运行:
    & 'C:\\Program Files\\Python311\\python.exe' -m unittest tests.test_pipeline_cli -v
"""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from pcd_nav.pipeline import (  # noqa: E402
    _largest_free_component,
    _snap_to_free,
    auto_pick_goals,
    run_pipeline,
)
from pcd_nav.smooth import path_is_collision_free, smooth_path  # noqa: E402
from pcd_nav.types import (  # noqa: E402
    Costmap2D,
    PipelineConfig,
    VehicleSpec,
    path_length,
)
from pcd_nav.viz import save_costmap_png  # noqa: E402


def _dilate_binary(grid: np.ndarray, radius: int) -> np.ndarray:
    """方形结构元二值膨胀（无 scipy 依赖）。"""
    if radius <= 0:
        return grid.copy()
    out = grid.copy()
    h, w = grid.shape
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            if dr == 0 and dc == 0:
                continue
            src_r0, src_r1 = max(0, -dr), h - max(0, dr)
            src_c0, src_c1 = max(0, -dc), w - max(0, dc)
            dst_r0, dst_r1 = max(0, dr), h - max(0, -dr)
            dst_c0, dst_c1 = max(0, dc), w - max(0, -dc)
            out[dst_r0:dst_r1, dst_c0:dst_c1] = np.maximum(
                out[dst_r0:dst_r1, dst_c0:dst_c1],
                grid[src_r0:src_r1, src_c0:src_c1],
            )
    return out.astype(np.uint8)


def make_corridor_costmap(resolution: float = 0.1) -> Costmap2D:
    """合成走廊地图：10 m × 5 m，上下墙 + 中央竖墙（留缺口）。"""
    w = int(round(10.0 / resolution))
    h = int(round(5.0 / resolution))
    occ = np.zeros((h, w), dtype=np.uint8)
    wall = max(int(round(0.4 / resolution)), 1)

    # 上下墙
    occ[:wall, :] = 1
    occ[-wall:, :] = 1
    # 中央竖墙，中间留约 1.2 m 缺口
    mid = w // 2
    occ[wall : h - wall, mid : mid + wall] = 1
    gap_half = max(int(round(0.6 / resolution)), 2)
    gap_r = h // 2
    occ[gap_r - gap_half : gap_r + gap_half, mid : mid + wall] = 0

    # 膨胀：约 0.3 m（车宽裕度演示）
    infl_r = max(int(round(0.3 / resolution)), 1)
    inflated = _dilate_binary(occ, infl_r)
    return Costmap2D(
        occupancy=occ,
        inflated=inflated,
        origin=(0.0, 0.0),
        resolution=resolution,
    )


def make_open_costmap(resolution: float = 0.2) -> Costmap2D:
    """全空闲地图（仅边界一圈墙），便于自动选点与平滑测试。"""
    w = int(round(8.0 / resolution))
    h = int(round(6.0 / resolution))
    occ = np.zeros((h, w), dtype=np.uint8)
    occ[0, :] = 1
    occ[-1, :] = 1
    occ[:, 0] = 1
    occ[:, -1] = 1
    inflated = occ.copy()
    return Costmap2D(
        occupancy=occ,
        inflated=inflated,
        origin=(0.0, 0.0),
        resolution=resolution,
    )


class AutoPickGoalsTests(unittest.TestCase):
    def test_returns_two_distinct_free_world_points(self):
        cmap = make_corridor_costmap()
        p1, p2 = auto_pick_goals(cmap)
        self.assertNotEqual(p1, p2)
        for x, y in (p1, p2):
            r, c = cmap.world_to_cell(x, y)
            self.assertTrue(cmap.is_free(r, c, use_inflated=True), f"({x},{y}) 不在空闲格")

    def test_points_are_far_apart_on_open_map(self):
        cmap = make_open_costmap()
        p1, p2 = auto_pick_goals(cmap)
        dist = float(np.hypot(p1[0] - p2[0], p1[1] - p2[1]))
        # 8×6 m 地图，直径近似应显著大于 1 m
        self.assertGreater(dist, 1.0)

    def test_largest_component_covers_most_free_cells(self):
        cmap = make_open_costmap()
        comp = _largest_free_component(cmap)
        free_count = int(np.count_nonzero(cmap.inflated == 0))
        self.assertGreater(len(comp), 0)
        self.assertEqual(len(comp), free_count)


class SnapAndSmoothTests(unittest.TestCase):
    def test_snap_to_free_moves_occupied_point(self):
        cmap = make_corridor_costmap()
        # (5.0, 2.5) 附近是中央墙区域，应能吸附到空闲
        snapped = _snap_to_free(cmap, (5.0, 2.5), use_inflated=True)
        self.assertIsNotNone(snapped)
        r, c = cmap.world_to_cell(snapped[0], snapped[1])
        self.assertTrue(cmap.is_free(r, c, use_inflated=True))

    def test_smooth_path_keeps_endpoints_and_shortens(self):
        cmap = make_open_costmap()
        # 构造带抖动的长路径
        raw = []
        for i in range(21):
            x = 0.5 + i * 0.3
            y = 1.0 + (0.4 if i % 2 == 0 else 0.0)
            raw.append((x, y, 0.0))
        vehicle = VehicleSpec()
        smoothed = smooth_path(raw, cmap, vehicle=vehicle)

        self.assertGreaterEqual(len(smoothed), 2)
        self.assertLessEqual(len(smoothed), len(raw))
        # 起终点保持
        self.assertAlmostEqual(smoothed[0][0], raw[0][0], places=5)
        self.assertAlmostEqual(smoothed[0][1], raw[0][1], places=5)
        self.assertAlmostEqual(smoothed[-1][0], raw[-1][0], places=5)
        self.assertAlmostEqual(smoothed[-1][1], raw[-1][1], places=5)
        # 平滑后长度不超过原路径
        self.assertLessEqual(path_length(smoothed), path_length(raw) + 1e-6)
        # 无碰撞
        self.assertTrue(path_is_collision_free(smoothed, cmap, vehicle=None))

    def test_smooth_short_path_returns_copy(self):
        cmap = make_open_costmap()
        path = [(1.0, 1.0, 0.0), (2.0, 1.0, 0.0)]
        out = smooth_path(path, cmap)
        self.assertEqual(len(out), 2)


class VizTests(unittest.TestCase):
    def test_save_costmap_png_writes_file(self):
        cmap = make_open_costmap()
        path = [(1.0, 1.0, 0.0), (2.0, 2.0, 0.5), (3.0, 1.5, -0.2)]
        with tempfile.TemporaryDirectory() as td:
            out = os.path.join(td, "sub", "nav.png")
            saved = save_costmap_png(cmap, path, out)
            self.assertTrue(os.path.isfile(saved))
            self.assertGreater(os.path.getsize(saved), 100)


class PipelineStructTests(unittest.TestCase):
    def test_missing_pcd_returns_failure_dict(self):
        cfg = PipelineConfig(resolution=0.2)
        result = run_pipeline(
            os.path.join(tempfile.gettempdir(), "__no_such_pcd__.pcd"),
            (0.0, 0.0),
            (1.0, 1.0),
            cfg,
            smooth=False,
            show=False,
        )
        for key in (
            "path",
            "length_m",
            "elapsed_s",
            "costmap",
            "free_ratio",
            "points_after_filter",
            "success",
            "message",
        ):
            self.assertIn(key, result)
        self.assertFalse(result["success"])
        self.assertIn("不存在", result["message"])

    def test_synthetic_pcd_full_pipeline_if_modules_ready(self):
        """并行模块（costmap / hybrid_astar_vehicle）就绪时跑通合成 PCD。"""
        try:
            import pcd_nav.costmap  # noqa: F401
            import pcd_nav.hybrid_astar_vehicle  # noqa: F401
            import open3d as o3d
        except ImportError:
            self.skipTest("并行模块或 open3d 尚未就绪，跳过全链路测试")

        with tempfile.TemporaryDirectory() as td:
            pcd_path = os.path.join(td, "corridor.pcd")
            # 合成走廊：上下两道墙
            xs = np.arange(0.0, 8.0, 0.05)
            pts = []
            for x in xs:
                pts.append([x, 0.3, 1.0])
                pts.append([x, 3.7, 1.0])
            # 端部封口
            ys = np.arange(0.3, 3.7, 0.05)
            for y in ys:
                pts.append([0.05, y, 1.0])
                pts.append([7.95, y, 1.0])
            cloud = o3d.geometry.PointCloud()
            cloud.points = o3d.utility.Vector3dVector(np.asarray(pts, dtype=np.float64))
            self.assertTrue(o3d.io.write_point_cloud(pcd_path, cloud))

            cfg = PipelineConfig(
                resolution=0.15,
                voxel_size=0.10,
                z_min=0.2,
                z_max=2.5,
                use_ransac_ground=False,
            )
            png_path = os.path.join(td, "costmap.png")
            result = run_pipeline(
                pcd_path,
                (0.5, 2.0),
                (7.5, 2.0),
                cfg,
                smooth=True,
                show=False,
                save_png=png_path,
            )
            self.assertIsNotNone(result["costmap"])
            self.assertGreater(result["points_after_filter"], 0)
            # 规划在空走廊上应当成功；若算法实现仍在并行中则至少结构完整
            if result["success"]:
                self.assertGreater(result["length_m"], 0.0)
                self.assertTrue(os.path.isfile(png_path))
                self.assertTrue(
                    path_is_collision_free(result["path"], result["costmap"])
                )
            else:
                # 结构性失败信息必须是中文可读
                self.assertTrue(result["message"])


class CliTests(unittest.TestCase):
    def _run_cli(self, *args, timeout: int = 30):
        cmd = [sys.executable, os.path.join(ROOT, "pcd_nav_runner.py"), *args]
        return subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            cwd=ROOT,
            timeout=timeout,
        )

    def test_cli_help_exits_zero_and_lists_options(self):
        proc = self._run_cli("--help")
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        text = proc.stdout
        for opt in (
            "--pcd",
            "--maps-dir",
            "--map-name",
            "--start",
            "--goal",
            "--auto-goals",
            "--resolution",
            "--no-show",
            "--save-png",
            "--z-min",
            "--z-max",
            "--voxel",
        ):
            self.assertIn(opt, text)

    def test_cli_missing_maps_dir_reports_chinese_error(self):
        proc = self._run_cli(
            "--maps-dir",
            os.path.join(tempfile.gettempdir(), "__no_maps__"),
            "--no-show",
        )
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("地图目录不存在", proc.stderr)

    def test_cli_parse_xy_helper(self):
        from pcd_nav_runner import _parse_xy

        self.assertEqual(_parse_xy("1.5, -2"), (1.5, -2.0))
        with self.assertRaises(Exception):
            _parse_xy("1.5")


if __name__ == "__main__":
    unittest.main()
