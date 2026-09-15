"""点云加载与预处理工具。

职责：
- 从磁盘读取 binary PCD 点云；
- 体素降采样、高度带过滤、简易地面去除；
- 输出统一为 (N, 3) float64 的 numpy 数组。

本模块与原 2D 栅格导航完全解耦，仅依赖 open3d / numpy。
"""

from __future__ import annotations

import os
from typing import Union

import numpy as np

try:
    import open3d as o3d
except ImportError:  # pragma: no cover - 运行环境应已安装 open3d
    o3d = None


def _require_open3d() -> None:
    """若 open3d 不可用则抛出中文错误。"""
    if o3d is None:
        raise ValueError("open3d 未安装或导入失败，无法执行点云相关操作")


def _as_points_array(raw) -> np.ndarray:
    """将 open3d / 任意数组来源统一为 (N, 3) float64。"""
    pts = np.asarray(raw, dtype=np.float64)
    if pts.size == 0:
        return np.zeros((0, 3), dtype=np.float64)
    if pts.ndim == 1:
        pts = pts.reshape(1, -1)
    if pts.ndim != 2 or pts.shape[1] < 3:
        raise ValueError(f"点云数据形状非法：期望 (N, >=3)，实际 {pts.shape}")
    # 只取前三列 x/y/z
    return np.ascontiguousarray(pts[:, :3], dtype=np.float64)


def load_pcd_points(path: Union[str, os.PathLike]) -> np.ndarray:
    """读取 binary PCD 点云文件。

    参数:
        path: PCD 文件路径。

    返回:
        np.ndarray，形状 (N, 3)，dtype float64，列序为 x, y, z。

    异常:
        ValueError: 路径不存在、文件无法解析或 open3d 不可用时抛出（中文描述）。
    """
    _require_open3d()
    path_str = os.fspath(path)
    if not os.path.isfile(path_str):
        raise ValueError(f"PCD 文件不存在：{path_str}")

    try:
        # open3d 会按文件头自动识别 binary / ascii PCD
        pcd = o3d.io.read_point_cloud(path_str)
    except Exception as exc:  # noqa: BLE001 - 统一转中文 ValueError
        raise ValueError(f"读取 PCD 文件失败：{path_str}（{exc}）") from exc

    if pcd is None:
        raise ValueError(f"读取 PCD 文件失败：{path_str}（open3d 返回空结果）")

    try:
        n = len(pcd.points)
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"读取 PCD 文件失败：{path_str}（{exc}）") from exc

    if n == 0:
        # 空点云也视为合法输入，返回 (0,3)，便于下游统一处理
        return np.zeros((0, 3), dtype=np.float64)

    return _as_points_array(np.asarray(pcd.points))


def voxel_downsample(points: np.ndarray, voxel_size: float) -> np.ndarray:
    """按体素大小对点云降采样（取每个体素内点的均值）。

    参数:
        points: (N, 3) 点云。
        voxel_size: 体素边长（米）。voxel_size <= 0 时原样返回拷贝。

    返回:
        降采样后的 (M, 3) float64 点云；M <= N。
    """
    pts = _as_points_array(points)
    if voxel_size is None or voxel_size <= 0:
        return pts.copy()
    if pts.shape[0] == 0:
        return pts.copy()

    # 使用 open3d 的 VoxelDownsample（内部实现为体素中心代表点，近似均值）
    if o3d is not None:
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(pts)
        down = pcd.voxel_down_sample(voxel_size=float(voxel_size))
        return _as_points_array(np.asarray(down.points))

    # 回退：numpy 体素均值
    keys = np.floor(pts / float(voxel_size)).astype(np.int64)
    # 将三维体素索引压成唯一键
    keys -= keys.min(axis=0, keepdims=True)
    span = keys.max(axis=0) + 1
    flat = keys[:, 0] + keys[:, 1] * span[0] + keys[:, 2] * span[0] * span[1]
    order = np.argsort(flat, kind="mergesort")
    sorted_flat = flat[order]
    sorted_pts = pts[order]
    # 分组求均值
    uniq, start_idx = np.unique(sorted_flat, return_index=True)
    end_idx = np.append(start_idx[1:], len(sorted_flat))
    means = np.empty((len(uniq), 3), dtype=np.float64)
    for i, (s, e) in enumerate(zip(start_idx, end_idx)):
        means[i] = sorted_pts[s:e].mean(axis=0)
    return means


def height_band_filter(points: np.ndarray, z_min: float, z_max: float) -> np.ndarray:
    """保留 z 落在 [z_min, z_max] 闭区间内的点。

    参数:
        points: (N, 3) 点云。
        z_min: 高度下限（含）。
        z_max: 高度上限（含）。

    返回:
        过滤后的 (M, 3) float64 点云。
    """
    pts = _as_points_array(points)
    if pts.shape[0] == 0:
        return pts.copy()
    z = pts[:, 2]
    mask = (z >= float(z_min)) & (z <= float(z_max))
    return pts[mask].copy()


def remove_ground(points: np.ndarray, ground_z: float) -> np.ndarray:
    """简易地面去除：保留 z > ground_z 的点。

    参数:
        points: (N, 3) 点云。
        ground_z: 地面高度阈值（米）。

    返回:
        过滤后的 (M, 3) float64 点云。
    """
    pts = _as_points_array(points)
    if pts.shape[0] == 0:
        return pts.copy()
    mask = pts[:, 2] > float(ground_z)
    return pts[mask].copy()
