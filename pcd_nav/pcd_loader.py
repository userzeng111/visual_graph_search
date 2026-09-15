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


def ransac_ground_plane(
    points: np.ndarray,
    iterations: int = 200,
    inlier_threshold: float = 0.20,
    sample_size: int = 40000,
    seed: int = 0,
):
    """RANSAC 拟合主地面平面 z = a*x + b*y + c。

    返回:
        (a, b, c, inlier_ratio)；失败时 a=b=0, c=中位数 z, inlier_ratio=0。
    """
    pts = _as_points_array(points)
    if pts.shape[0] < 3:
        return 0.0, 0.0, 0.0, 0.0

    rng = np.random.default_rng(seed)
    n = pts.shape[0]
    # 优先从低高度点采样，避免树冠/屋顶主导拟合
    z_sorted_idx = np.argsort(pts[:, 2])
    low_n = max(int(n * 0.35), min(n, 5000))
    pool = pts[z_sorted_idx[:low_n]]
    if pool.shape[0] < 3:
        pool = pts
    if pool.shape[0] > int(sample_size):
        idx = rng.choice(pool.shape[0], size=int(sample_size), replace=False)
        sample = pool[idx]
    else:
        sample = pool

    best = (0.0, 0.0, float(np.median(pts[:, 2])), 0.0)
    best_count = -1
    xs, ys, zs = sample[:, 0], sample[:, 1], sample[:, 2]

    for _ in range(int(iterations)):
        i, j, k = rng.choice(len(sample), size=3, replace=False)
        p0, p1, p2 = sample[i], sample[j], sample[k]
        v1 = p1 - p0
        v2 = p2 - p0
        nrm = np.cross(v1, v2)
        if abs(nrm[2]) < 1e-8:
            continue
        # 地面法向应接近竖直，拒绝墙面等陡峭平面
        nn = np.linalg.norm(nrm)
        if nn < 1e-12:
            continue
        if abs(nrm[2]) / nn < 0.85:
            continue
        # n·(p-p0)=0 → z = a x + b y + c
        a = -nrm[0] / nrm[2]
        b = -nrm[1] / nrm[2]
        c = p0[2] - a * p0[0] - b * p0[1]
        residual = np.abs(a * xs + b * ys + c - zs)
        count = int(np.count_nonzero(residual < inlier_threshold))
        if count > best_count:
            best_count = count
            best = (float(a), float(b), float(c), count / float(len(sample)))

    # 用内点做一次最小二乘精修
    a, b, c, ratio = best
    if best_count > 10:
        residual = np.abs(a * xs + b * ys + c - zs)
        inl = residual < inlier_threshold
        if int(inl.sum()) >= 3:
            A = np.stack([xs[inl], ys[inl], np.ones(int(inl.sum()))], axis=1)
            coef, *_ = np.linalg.lstsq(A, zs[inl], rcond=None)
            a, b, c = float(coef[0]), float(coef[1]), float(coef[2])
            residual = np.abs(a * xs + b * ys + c - zs)
            ratio = float(np.mean(residual < inlier_threshold))
    return a, b, c, ratio


def extract_voxel_ground_candidates(
    points: np.ndarray,
    voxel_xy: float = 2.0,
    low_percentile: float = 15.0,
    min_points_per_voxel: int = 5,
):
    """按 XY 体素切块，在每块内取低分位点作为地面候选。

    返回:
        candidates: (M,3) 地面候选点
        meta: dict 含 voxel_xy、voxel_count 等
    """
    pts = _as_points_array(points)
    if pts.shape[0] == 0:
        return pts.copy(), {"voxel_xy": voxel_xy, "voxel_count": 0}

    v = max(float(voxel_xy), 1e-3)
    ox = float(pts[:, 0].min())
    oy = float(pts[:, 1].min())
    cols = np.floor((pts[:, 0] - ox) / v).astype(np.int64)
    rows = np.floor((pts[:, 1] - oy) / v).astype(np.int64)
    h = int(rows.max()) + 1
    w = int(cols.max()) + 1
    # 超大图自动放大体素
    if h * w > 2_000_000:
        scale = float(np.sqrt(h * w / 2_000_000.0))
        v *= scale
        cols = np.floor((pts[:, 0] - ox) / v).astype(np.int64)
        rows = np.floor((pts[:, 1] - oy) / v).astype(np.int64)
        h = int(rows.max()) + 1
        w = int(cols.max()) + 1

    key = rows * (w + 1) + cols
    order = np.argsort(key, kind="mergesort")
    key_s = key[order]
    pts_s = pts[order]
    # 分组边界
    boundaries = np.flatnonzero(np.diff(key_s)) + 1
    starts = np.concatenate([[0], boundaries])
    ends = np.concatenate([boundaries, [len(key_s)]])

    cands = []
    used_voxels = 0
    for s, e in zip(starts, ends):
        if e - s < int(min_points_per_voxel):
            continue
        block = pts_s[s:e]
        zthr = np.percentile(block[:, 2], low_percentile)
        # 取不高于该分位 + 小容差的点
        mask = block[:, 2] <= zthr + 0.05
        sel = block[mask]
        if sel.shape[0] == 0:
            continue
        cands.append(sel)
        used_voxels += 1

    if not cands:
        # 兜底：全局低分位
        zthr = np.percentile(pts[:, 2], low_percentile)
        return pts[pts[:, 2] <= zthr + 0.05].copy(), {
            "voxel_xy": v,
            "voxel_count": 0,
            "fallback": True,
        }

    candidates = np.concatenate(cands, axis=0)
    meta = {
        "voxel_xy": float(v),
        "voxel_count": int(used_voxels),
        "candidate_count": int(candidates.shape[0]),
        "low_percentile": float(low_percentile),
    }
    return candidates, meta


def fit_xy_aligned_plane(
    points: np.ndarray,
    iterations: int = 300,
    inlier_threshold: float = 0.15,
    min_normal_z: float = 0.92,
    sample_size: int = 50000,
    seed: int = 0,
):
    """在候选点上拟合「贴近 XY 平面」的单一地面平面 z=ax+by+c。

    强约束 |n_z|/|n| >= min_normal_z，拒绝墙面/陡坡。
    返回 (a, b, c, inlier_ratio, inlier_mask_on_points)。
    """
    pts = _as_points_array(points)
    if pts.shape[0] < 3:
        z0 = float(pts[0, 2]) if pts.shape[0] else 0.0
        return 0.0, 0.0, z0, 0.0, np.zeros(pts.shape[0], dtype=bool)

    rng = np.random.default_rng(seed)
    if pts.shape[0] > int(sample_size):
        idx = rng.choice(pts.shape[0], size=int(sample_size), replace=False)
        sample = pts[idx]
    else:
        sample = pts

    xs, ys, zs = sample[:, 0], sample[:, 1], sample[:, 2]
    best = (0.0, 0.0, float(np.median(zs)), 0.0)
    best_count = -1

    for _ in range(int(iterations)):
        i, j, k = rng.choice(len(sample), size=3, replace=False)
        p0, p1, p2 = sample[i], sample[j], sample[k]
        nrm = np.cross(p1 - p0, p2 - p0)
        nn = float(np.linalg.norm(nrm))
        if nn < 1e-12:
            continue
        if abs(nrm[2]) / nn < float(min_normal_z):
            continue
        a = -nrm[0] / nrm[2]
        b = -nrm[1] / nrm[2]
        c = p0[2] - a * p0[0] - b * p0[1]
        residual = np.abs(a * xs + b * ys + c - zs)
        count = int(np.count_nonzero(residual < inlier_threshold))
        if count > best_count:
            best_count = count
            best = (float(a), float(b), float(c), count / float(len(sample)))

    a, b, c, ratio = best
    if best_count > 10:
        residual = np.abs(a * xs + b * ys + c - zs)
        inl = residual < inlier_threshold
        if int(inl.sum()) >= 3:
            A = np.stack([xs[inl], ys[inl], np.ones(int(inl.sum()))], axis=1)
            coef, *_ = np.linalg.lstsq(A, zs[inl], rcond=None)
            a, b, c = float(coef[0]), float(coef[1]), float(coef[2])
            residual = np.abs(a * xs + b * ys + c - zs)
            ratio = float(np.mean(residual < inlier_threshold))

    # 对全量候选点求 mask
    if pts.shape[0]:
        residual_all = np.abs(a * pts[:, 0] + b * pts[:, 1] + c - pts[:, 2])
        inlier_mask = residual_all < inlier_threshold
        ratio_all = float(np.mean(inlier_mask)) if pts.shape[0] else 0.0
    else:
        inlier_mask = np.zeros(0, dtype=bool)
        ratio_all = 0.0
    return a, b, c, ratio_all, inlier_mask


def estimate_local_ground_plane(
    points: np.ndarray,
    voxel_xy: float = 2.0,
    low_percentile: float = 15.0,
    inlier_threshold: float = 0.15,
    min_normal_z: float = 0.92,
):
    """体素切块取地面候选 → 拟合贴近 XY 的单一局部平面。

    返回 dict:
        plane=(a,b,c), inlier_ratio, candidates, candidate_mask_on_candidates,
        meta
    """
    pts = _as_points_array(points)
    cands, meta = extract_voxel_ground_candidates(
        pts, voxel_xy=voxel_xy, low_percentile=low_percentile
    )
    a, b, c, ratio, mask = fit_xy_aligned_plane(
        cands, inlier_threshold=inlier_threshold, min_normal_z=min_normal_z
    )
    return {
        "plane": (a, b, c),
        "inlier_ratio": float(ratio),
        "candidates": cands,
        "candidate_inlier_mask": mask,
        "meta": meta,
    }


def ground_height(xy, plane) -> np.ndarray:
    """由平面系数计算 ground(x,y)。plane=(a,b,c)。"""
    a, b, c = plane
    xy = np.asarray(xy, dtype=np.float64)
    if xy.ndim == 1:
        return a * xy[0] + b * xy[1] + c
    return a * xy[:, 0] + b * xy[:, 1] + c


def filter_relative_obstacles(
    points: np.ndarray,
    plane,
    rel_min: float = 0.25,
    rel_max: float = 1.80,
    local_ground: bool = True,
    cell: float = 1.0,
) -> np.ndarray:
    """保留相对地面高度在 [rel_min, rel_max] 的近地障碍点。

    local_ground=True 时，地面高度取「RANSAC 平面」与「局部 XY 柱 min_z」的较小值，
    以适应多层/起伏的 LIO 全局地图。
    """
    pts = _as_points_array(points)
    if pts.shape[0] == 0:
        return pts.copy()

    g = ground_height(pts[:, :2], plane)
    if local_ground and cell and cell > 0:
        ox = float(pts[:, 0].min())
        oy = float(pts[:, 1].min())
        cols = np.floor((pts[:, 0] - ox) / cell).astype(np.int64)
        rows = np.floor((pts[:, 1] - oy) / cell).astype(np.int64)
        h = int(rows.max()) + 1
        w = int(cols.max()) + 1
        # 避免超大图：限制网格
        if h * w > 8_000_000:
            cell = cell * max(h, w) / 2000.0
            cols = np.floor((pts[:, 0] - ox) / cell).astype(np.int64)
            rows = np.floor((pts[:, 1] - oy) / cell).astype(np.int64)
            h = int(rows.max()) + 1
            w = int(cols.max()) + 1
        mins = np.full((h, w), np.inf, dtype=np.float64)
        np.minimum.at(mins, (rows, cols), pts[:, 2])
        cell_min = mins[rows, cols]
        # 仅在柱内确有点时用局部 min；否则退回平面
        local_ok = np.isfinite(cell_min)
        g = np.where(local_ok, np.minimum(g, cell_min), g)

    rel = pts[:, 2] - g
    mask = (rel >= float(rel_min)) & (rel <= float(rel_max))
    return pts[mask].copy()
