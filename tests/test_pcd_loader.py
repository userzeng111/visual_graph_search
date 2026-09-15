"""pcd_loader 单元测试。"""

from __future__ import annotations

import os
import tempfile
import unittest

import numpy as np

from pcd_nav.pcd_loader import (
    height_band_filter,
    load_pcd_points,
    remove_ground,
    voxel_downsample,
)


def _write_binary_pcd(path: str, points: np.ndarray) -> None:
    """手工写一个最小可用的 binary PCD 文件（仅供测试）。"""
    n = int(points.shape[0])
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    ).encode("ascii")
    body = np.ascontiguousarray(points, dtype=np.float32).tobytes()
    with open(path, "wb") as f:
        f.write(header)
        f.write(body)


class PcdLoaderTests(unittest.TestCase):
    def test_load_pcd_points_missing_path_raises_chinese_value_error(self):
        """路径不存在时抛出中文 ValueError。"""
        with self.assertRaises(ValueError) as ctx:
            load_pcd_points("this_file_does_not_exist.pcd")
        self.assertIn("不存在", str(ctx.exception))

    def test_load_pcd_points_roundtrip(self):
        """读写 binary PCD 后点云数据一致。"""
        pts = np.array(
            [
                [0.0, 0.0, 0.5],
                [1.0, 0.0, 1.0],
                [0.0, 1.0, 1.5],
                [1.0, 1.0, 2.0],
            ],
            dtype=np.float64,
        )
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "test.pcd")
            _write_binary_pcd(path, pts)
            loaded = load_pcd_points(path)
        self.assertEqual(loaded.shape, (4, 3))
        self.assertEqual(loaded.dtype, np.float64)
        np.testing.assert_allclose(loaded, pts, rtol=1e-5)

    def test_voxel_downsample_nonpositive_returns_copy(self):
        """voxel_size <= 0 时原样返回。"""
        pts = np.random.default_rng(0).random((10, 3))
        out0 = voxel_downsample(pts, 0.0)
        out_neg = voxel_downsample(pts, -1.0)
        np.testing.assert_array_equal(out0, pts)
        np.testing.assert_array_equal(out_neg, pts)
        # 返回的是拷贝，不应共享内存
        self.assertIsNot(out0, pts)

    def test_voxel_downsample_reduces_count(self):
        """同一小体素内多点应被合并。"""
        # 在 [0, 0.05) 立方体内放 8 个点，voxel_size=0.1 应合并为 1 个
        pts = np.array(
            [[0.01, 0.01, 0.01], [0.02, 0.02, 0.02], [0.03, 0.01, 0.02]],
            dtype=np.float64,
        )
        out = voxel_downsample(pts, 0.1)
        self.assertEqual(out.shape[0], 1)
        # 均值应落在该体素内
        self.assertTrue(np.all(out[0] >= 0.0) and np.all(out[0] < 0.1))

    def test_height_band_filter(self):
        """只保留 z ∈ [z_min, z_max] 的点。"""
        pts = np.array(
            [
                [0.0, 0.0, 0.0],   # 低于下限
                [0.0, 0.0, 0.5],   # 在区间内
                [0.0, 0.0, 1.0],   # 在区间内（含边界）
                [0.0, 0.0, 2.0],   # 高于上限
            ],
            dtype=np.float64,
        )
        out = height_band_filter(pts, z_min=0.3, z_max=1.0)
        self.assertEqual(out.shape[0], 2)
        np.testing.assert_allclose(out[:, 2], [0.5, 1.0])

    def test_remove_ground(self):
        """保留 z > ground_z 的点。"""
        pts = np.array(
            [
                [0.0, 0.0, 0.0],    # 地面
                [0.0, 0.0, 0.15],   # 恰好等于 ground_z，应被去除
                [0.0, 0.0, 0.20],   # 高于地面
                [0.0, 0.0, 1.0],    # 高于地面
            ],
            dtype=np.float64,
        )
        out = remove_ground(pts, ground_z=0.15)
        self.assertEqual(out.shape[0], 2)
        np.testing.assert_allclose(out[:, 2], [0.20, 1.0])

    def test_empty_points_arrays(self):
        """空点云输入不会崩溃。"""
        empty = np.zeros((0, 3), dtype=np.float64)
        self.assertEqual(voxel_downsample(empty, 0.1).shape, (0, 3))
        self.assertEqual(height_band_filter(empty, 0.0, 1.0).shape, (0, 3))
        self.assertEqual(remove_ground(empty, 0.0).shape, (0, 3))


if __name__ == "__main__":
    unittest.main()
