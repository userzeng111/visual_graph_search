"""车辆 footprint 碰撞检测与运动学离散化辅助。

不复制 VehicleSpec（定义在 types.py），本模块只提供：
- footprint_cells: 车体多边形覆盖的栅格集合
- is_pose_free: 某位姿下车体是否无致命碰撞
- pose_key: (x, y, yaw) 连续状态 → 离散键
"""

from __future__ import annotations

from typing import Set, Tuple

import numpy as np

from pcd_nav.types import Costmap2D, VehicleSpec

# 采样间距相对分辨率的倍数：1.0 在分辨率与车体尺寸匹配时足够
_SAMPLE_SCALE = 1.0


def footprint_cells(
    costmap: Costmap2D,
    x: float,
    y: float,
    yaw: float,
    vehicle: VehicleSpec,
) -> Set[Tuple[int, int]]:
    """返回与车体矩形 footprint 相交的栅格 (row, col) 集合。

    在车体局部矩形内按分辨率采样（含边界），旋转平移后落入栅格；
    另加四角点兜底。
    """
    res = float(costmap.resolution)
    x0, x1 = float(vehicle.footprint_x[0]), float(vehicle.footprint_x[1])
    y0, y1 = float(vehicle.footprint_y[0]), float(vehicle.footprint_y[1])

    step = max(res * _SAMPLE_SCALE, 1e-6)
    nx = max(int(np.ceil((x1 - x0) / step)) + 1, 2)
    ny = max(int(np.ceil((y1 - y0) / step)) + 1, 2)

    xs = np.linspace(x0, x1, nx, dtype=np.float64)
    ys = np.linspace(y0, y1, ny, dtype=np.float64)
    local_x, local_y = np.meshgrid(xs, ys, indexing="ij")
    local_x = local_x.ravel()
    local_y = local_y.ravel()

    c = float(np.cos(yaw))
    s = float(np.sin(yaw))
    world_x = x + local_x * c - local_y * s
    world_y = y + local_x * s + local_y * c

    ox, oy = costmap.origin
    inv_res = 1.0 / res
    cols = np.floor((world_x - ox) * inv_res).astype(np.int64)
    rows = np.floor((world_y - oy) * inv_res).astype(np.int64)

    cells: Set[Tuple[int, int]] = set(zip(rows.tolist(), cols.tolist()))

    corners = vehicle.footprint_corners(x, y, yaw)
    for cx, cy in corners:
        r, col = costmap.world_to_cell(float(cx), float(cy))
        cells.add((r, col))

    return cells


def is_pose_free(
    costmap: Costmap2D,
    x: float,
    y: float,
    yaw: float,
    vehicle: VehicleSpec,
    use_inflated: bool = False,
) -> bool:
    """位姿是否无碰撞。

    默认对 footprint 使用原始占据栅格，避免与预膨胀叠加。
    use_inflated=True 时改查膨胀图。
    """
    cr, cc = costmap.world_to_cell(float(x), float(y))
    if not costmap.is_free(cr, cc, use_inflated=use_inflated):
        return False

    cells = footprint_cells(costmap, x, y, yaw, vehicle)
    grid = costmap.inflated if use_inflated else costmap.occupancy
    h, w = grid.shape
    for r, col in cells:
        if r < 0 or r >= h or col < 0 or col >= w:
            return False
        if int(grid[r, col]) != 0:
            return False
    return True


def pose_key(
    x: float,
    y: float,
    yaw: float,
    xy_res: float,
    heading_bins: int,
) -> Tuple[int, int, int]:
    """连续位姿 → 离散状态键 (ix, iy, ih)。

    - x/y 按 xy_res 向下取整到格
    - yaw 归一化到 [0, 2π) 后均分 heading_bins 个桶
    """
    ix = int(np.floor(x / xy_res))
    iy = int(np.floor(y / xy_res))
    two_pi = 2.0 * np.pi
    # 归一化到 [0, 2π)
    yaw_norm = float(yaw) % two_pi
    ih = int(yaw_norm / two_pi * heading_bins) % int(heading_bins)
    return ix, iy, ih
