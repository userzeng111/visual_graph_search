"""点云 → 2D 占据栅格代价地图构建。

职责：
- 将 (N, 3) 点云投影到 XY 平面，栅格化为 occupancy；
- 对 occupancy 做圆形结构元膨胀，得到 inflated；
- 输出共享契约 Costmap2D（见 pcd_nav.types）。

与原 2D 栅格导航完全解耦。
"""

from __future__ import annotations

from typing import Optional

import numpy as np

from pcd_nav.types import Costmap2D, PipelineConfig


def _as_points_array(raw) -> np.ndarray:
    """统一输入为 (N, 3) float64。"""
    pts = np.asarray(raw, dtype=np.float64)
    if pts.size == 0:
        return np.zeros((0, 3), dtype=np.float64)
    if pts.ndim == 1:
        pts = pts.reshape(1, -1)
    if pts.ndim != 2 or pts.shape[1] < 3:
        raise ValueError(f"点云数据形状非法：期望 (N, >=3)，实际 {pts.shape}")
    return np.ascontiguousarray(pts[:, :3], dtype=np.float64)


def make_corridor_points(
    corridor_width: float = 1.0,
    corridor_length: float = 5.0,
    wall_thickness: float = 0.2,
    point_spacing: float = 0.05,
    height_min: float = 0.0,
    height_max: float = 1.0,
) -> np.ndarray:
    """生成合成走廊点云：两面平行墙沿 +X 方向延伸，通道在中间。

    便于在无真实 PCD 时做单元测试与可视化调试。

    返回:
        (N, 3) float64 点云。
    """
    xs = np.arange(0.0, corridor_length, point_spacing, dtype=np.float64)
    zs = np.arange(height_min, height_max, point_spacing, dtype=np.float64)
    if xs.size == 0:
        xs = np.array([0.0], dtype=np.float64)
    if zs.size == 0:
        zs = np.array([height_min], dtype=np.float64)

    # 下侧墙：y ∈ [-corridor_width/2 - wall_thickness, -corridor_width/2]
    y_lo = np.arange(
        -corridor_width / 2.0 - wall_thickness,
        -corridor_width / 2.0,
        point_spacing,
        dtype=np.float64,
    )
    # 上侧墙：y ∈ [corridor_width/2, corridor_width/2 + wall_thickness]
    y_hi = np.arange(
        corridor_width / 2.0,
        corridor_width / 2.0 + wall_thickness,
        point_spacing,
        dtype=np.float64,
    )
    if y_lo.size == 0:
        y_lo = np.array([-corridor_width / 2.0], dtype=np.float64)
    if y_hi.size == 0:
        y_hi = np.array([corridor_width / 2.0], dtype=np.float64)

    def _wall(ys: np.ndarray) -> np.ndarray:
        gx, gy, gz = np.meshgrid(xs, ys, zs, indexing="ij")
        return np.stack(
            [gx.reshape(-1), gy.reshape(-1), gz.reshape(-1)],
            axis=1,
        ).astype(np.float64)

    return np.concatenate([_wall(y_lo), _wall(y_hi)], axis=0)


def _circular_kernel(radius_cells: int) -> np.ndarray:
    """构造 (2r+1, 2r+1) 圆形结构元，中心与半径内为 1。"""
    r = int(radius_cells)
    yy, xx = np.mgrid[-r : r + 1, -r : r + 1]
    return ((yy * yy + xx * xx) <= r * r).astype(np.uint8)


def open_occupancy(occupancy: np.ndarray, radius_cells: int = 1) -> np.ndarray:
    """形态学开运算：先腐蚀再膨胀，去掉孤立噪点。

    radius_cells <= 0 时原样返回二值图。
    """
    binary = (np.asarray(occupancy) != 0).astype(np.uint8)
    r = int(radius_cells)
    if r <= 0:
        return binary
    try:
        from scipy import ndimage

        kernel = _circular_kernel(r)
        opened = ndimage.binary_opening(binary, structure=kernel)
        return opened.astype(np.uint8)
    except Exception:
        # 无 scipy 时退回：去掉 4 邻域全空的孤立占据格
        h, w = binary.shape
        out = binary.copy()
        for row in range(h):
            for col in range(w):
                if binary[row, col] == 0:
                    continue
                n = 0
                for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    rr, cc = row + dr, col + dc
                    if 0 <= rr < h and 0 <= cc < w and binary[rr, cc]:
                        n += 1
                if n == 0:
                    out[row, col] = 0
        return out


def inflate_occupancy(occupancy: np.ndarray, radius_cells: int) -> np.ndarray:
    """对占据栅格做圆形膨胀。

    优先使用 scipy.binary_dilation；无 scipy 时退回 Python 循环。
    """
    grid = np.asarray(occupancy)
    if grid.ndim != 2:
        raise ValueError(f"occupancy 必须是二维数组，实际 shape={grid.shape}")
    binary = (grid != 0).astype(np.uint8)
    r = int(radius_cells)
    if r <= 0:
        return binary.copy()

    kernel = _circular_kernel(r)
    try:
        from scipy import ndimage

        dilated = ndimage.binary_dilation(binary, structure=kernel)
        return dilated.astype(np.uint8)
    except Exception:
        pass

    h, w = binary.shape
    out = np.zeros((h, w), dtype=np.uint8)
    occupied = np.argwhere(binary > 0)
    k_off = np.argwhere(kernel > 0) - r
    for row, col in occupied:
        for kr, kc in k_off:
            rr = int(row) + int(kr)
            cc = int(col) + int(kc)
            if 0 <= rr < h and 0 <= cc < w:
                out[rr, cc] = 1
    return out


def build_costmap(
    points: np.ndarray,
    resolution: float = 0.1,
    min_points_per_cell: int = 1,
    inflation_radius: Optional[float] = None,
    opening_radius_cells: int = 1,
) -> Costmap2D:
    """将点云投影到 XY，构建 2D 代价地图。

    参数:
        points: (N, 3) 点云。
        resolution: 栅格分辨率（米/格），必须 > 0。
        min_points_per_cell: 判定占据的最小点数（含）。
        inflation_radius: 膨胀半径（米）；None 或 <=0 则不做膨胀。
        opening_radius_cells: 占据层开运算半径（格），去掉孤立噪点；0 关闭。

    返回:
        Costmap2D：occupancy 与 inflated 均为 0/1 的二维数组。
    """
    pts = _as_points_array(points)
    res = float(resolution)
    if res <= 0:
        raise ValueError(f"resolution 必须 > 0，实际为 {resolution}")
    min_pts = int(min_points_per_cell)
    if min_pts < 1:
        min_pts = 1

    if pts.shape[0] == 0:
        occ = np.zeros((1, 1), dtype=np.uint8)
        inflated = occ.copy()
        return Costmap2D(
            occupancy=occ,
            inflated=inflated,
            origin=(0.0, 0.0),
            resolution=res,
        )

    xs = pts[:, 0]
    ys = pts[:, 1]
    min_x = float(xs.min())
    min_y = float(ys.min())
    max_x = float(xs.max())
    max_y = float(ys.max())

    origin_x = min_x - res
    origin_y = min_y - res
    width = int(np.ceil((max_x - origin_x) / res)) + 1
    height = int(np.ceil((max_y - origin_y) / res)) + 1
    width = max(width, 1)
    height = max(height, 1)

    cols = np.floor((xs - origin_x) / res).astype(np.int64)
    rows = np.floor((ys - origin_y) / res).astype(np.int64)
    np.clip(cols, 0, width - 1, out=cols)
    np.clip(rows, 0, height - 1, out=rows)

    counts = np.zeros((height, width), dtype=np.int64)
    np.add.at(counts, (rows, cols), 1)
    occupancy = (counts >= min_pts).astype(np.uint8)

    # 去孤立噪点，避免树冠碎点/回波噪声把空地打成碎障碍
    if opening_radius_cells and int(opening_radius_cells) > 0:
        occupancy = open_occupancy(occupancy, int(opening_radius_cells))

    if inflation_radius is not None and float(inflation_radius) > 0:
        radius_cells = int(np.ceil(float(inflation_radius) / res))
        inflated = inflate_occupancy(occupancy, radius_cells)
    else:
        inflated = occupancy.copy()

    return Costmap2D(
        occupancy=occupancy,
        inflated=inflated,
        origin=(origin_x, origin_y),
        resolution=res,
    )


def costmap_from_config(points: np.ndarray, cfg: PipelineConfig) -> Costmap2D:
    """按 PipelineConfig 便捷构建代价地图。

    膨胀半径取 cfg.vehicle.inflation_radius；cfg.inflate 为 False 时不膨胀。
    """
    if cfg is None:
        raise ValueError("cfg 不能为 None")
    inflation_radius: Optional[float] = None
    if getattr(cfg, "inflate", True):
        inflation_radius = float(cfg.vehicle.inflation_radius)
    return build_costmap(
        points,
        resolution=float(cfg.resolution),
        min_points_per_cell=int(cfg.min_points_per_cell),
        inflation_radius=inflation_radius,
        opening_radius_cells=int(getattr(cfg, "opening_radius_cells", 1)),
    )


def normalize_ground_to_zero(points: np.ndarray, plane=None, local_ground: bool = True, cell: float = 1.0):
    """将点云地面归零：z' = z - ground(x,y)。"""
    from pcd_nav.pcd_loader import ground_height

    pts = _as_points_array(points)
    if pts.shape[0] == 0:
        return pts.copy()
    if plane is None:
        plane = (0.0, 0.0, float(np.median(pts[:, 2])))

    g = ground_height(pts[:, :2], plane)
    if local_ground and cell and cell > 0:
        ox = float(pts[:, 0].min())
        oy = float(pts[:, 1].min())
        cols = np.floor((pts[:, 0] - ox) / cell).astype(np.int64)
        rows = np.floor((pts[:, 1] - oy) / cell).astype(np.int64)
        h = int(rows.max()) + 1
        w = int(cols.max()) + 1
        if h * w <= 8_000_000:
            mins = np.full((h, w), np.inf, dtype=np.float64)
            np.minimum.at(mins, (rows, cols), pts[:, 2])
            cell_min = mins[rows, cols]
            local_ok = np.isfinite(cell_min)
            g = np.where(local_ok, np.minimum(g, cell_min), g)

    out = pts.copy()
    out[:, 2] = pts[:, 2] - g
    return out


def build_regional_costmap(
    points: np.ndarray,
    resolution: float = 0.2,
    min_points_per_cell: int = 1,
    inflation_radius: Optional[float] = None,
    opening_radius_cells: int = 1,
    vehicle_height: float = 1.5,
    low_obstacle_h: float = 0.30,
    headroom_h: float = 0.50,
    high_passable_h: float = 3.5,
) -> Costmap2D:
    """按高度区域构建分层代价地图（输入点云须已地面归零）。

    区域 region:
      0 空闲 | 1 低障 | 2 车体+头碰致命 | 3 纯高空(可穿越) | 4 膨胀
    """
    pts = _as_points_array(points)
    res = float(resolution)
    if res <= 0:
        raise ValueError("resolution 必须 > 0")
    min_pts = max(1, int(min_points_per_cell))

    if pts.shape[0] == 0:
        occ = np.zeros((1, 1), dtype=np.uint8)
        return Costmap2D(
            occupancy=occ,
            inflated=occ.copy(),
            origin=(0.0, 0.0),
            resolution=res,
            cost=np.zeros((1, 1), dtype=np.uint8),
            region=np.zeros((1, 1), dtype=np.uint8),
        )

    xs, ys, zs = pts[:, 0], pts[:, 1], pts[:, 2]
    origin_x = float(xs.min()) - res
    origin_y = float(ys.min()) - res
    width = max(int(np.ceil((xs.max() - origin_x) / res)) + 1, 1)
    height = max(int(np.ceil((ys.max() - origin_y) / res)) + 1, 1)
    cols = np.clip(np.floor((xs - origin_x) / res).astype(np.int64), 0, width - 1)
    rows = np.clip(np.floor((ys - origin_y) / res).astype(np.int64), 0, height - 1)

    def count_mask(mask: np.ndarray) -> np.ndarray:
        c = np.zeros((height, width), dtype=np.int32)
        np.add.at(c, (rows[mask], cols[mask]), 1)
        return c

    low_h = float(low_obstacle_h)
    # 车高 + 头碰余量 = 致命上界
    veh_h = float(vehicle_height) + float(headroom_h)
    high_h = max(float(high_passable_h), veh_h + 0.5)

    c_low = count_mask((zs >= -0.05) & (zs < low_h))
    c_mid = count_mask((zs >= low_h) & (zs <= veh_h))
    c_high = count_mask((zs > veh_h) & (zs <= high_h))

    m_low = (c_low >= min_pts).astype(np.uint8)
    m_mid = (c_mid >= min_pts).astype(np.uint8)
    m_high = (c_high >= min_pts).astype(np.uint8)
    m_near = ((c_low + c_mid) >= min_pts).astype(np.uint8)
    m_high_solid = (m_high & m_near).astype(np.uint8)
    m_high_only = (m_high & (1 - m_near)).astype(np.uint8)

    op = int(opening_radius_cells)
    if op > 0:
        m_low = open_occupancy(m_low, op)
        m_mid = open_occupancy(m_mid, op)
        m_high_solid = open_occupancy(m_high_solid, op)

    occupancy = ((m_mid | m_low | m_high_solid) > 0).astype(np.uint8)
    if op > 0:
        occupancy = open_occupancy(occupancy, op)

    if inflation_radius is not None and float(inflation_radius) > 0:
        radius_cells = int(np.ceil(float(inflation_radius) / res))
        inflated = inflate_occupancy(occupancy, radius_cells)
    else:
        inflated = occupancy.copy()

    region = np.zeros((height, width), dtype=np.uint8)
    region[m_high_only > 0] = 3
    region[m_low > 0] = 1
    region[m_mid > 0] = 2
    region[m_high_solid > 0] = 2
    infl_only = (inflated > 0) & (occupancy == 0)
    region[infl_only] = 4

    cost = np.zeros((height, width), dtype=np.uint8)
    cost[region == 3] = 15
    cost[region == 4] = 35
    cost[region == 1] = 60
    cost[occupancy > 0] = 100

    return Costmap2D(
        occupancy=occupancy,
        inflated=inflated,
        origin=(origin_x, origin_y),
        resolution=res,
        cost=cost,
        region=region,
    )
