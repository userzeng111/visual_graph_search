"""路径平滑：短程捷径 + 线段碰撞检查。

策略：
- 贪心向前跳点：在有限窗口内尝试跳过中间路径点，
  仅当新线段与代价地图（膨胀层）及可选 footprint 均无碰撞时才接受；
- 平滑后按相邻点重算 yaw，保证 (x, y, yaw) 三元组完整；
- 不依赖外部碰撞库，碰撞检查用栅格采样 + footprint 角点粗检。
"""

from __future__ import annotations

from math import atan2, hypot
from typing import List, Optional, Sequence, Tuple

from pcd_nav.types import Path, PathPoint, VehicleSpec

# 路径点类型宽松别名
_Point2 = Tuple[float, float]


def _segment_collision_free(
    costmap,
    p0: _Point2,
    p1: _Point2,
    vehicle: Optional[VehicleSpec] = None,
    step: Optional[float] = None,
) -> bool:
    """检查线段 p0→p1 是否无碰撞。

    做法：
    1. 沿线段按 step 采样，中心点须落在 inflated 空闲格；
    2. 若提供 vehicle，再用 footprint 四角对 occupancy 做粗检
       （长车体仅靠中心膨胀不够保守时的补充）。
    """
    x0, y0 = float(p0[0]), float(p0[1])
    x1, y1 = float(p1[0]), float(p1[1])
    dist = hypot(x1 - x0, y1 - y0)

    if step is None or step <= 0:
        step = max(float(costmap.resolution) * 0.5, 1e-3)

    # 退化为点
    n = max(int(dist / step) + 1, 2)
    yaw = atan2(y1 - y0, x1 - x0) if dist > 1e-9 else 0.0

    for i in range(n + 1):
        t = i / float(n)
        x = x0 + (x1 - x0) * t
        y = y0 + (y1 - y0) * t

        row, col = costmap.world_to_cell(x, y)
        if not costmap.is_free(row, col, use_inflated=True):
            return False

        if vehicle is not None:
            # footprint 角点对未膨胀占据层检查
            try:
                corners = vehicle.footprint_corners(x, y, yaw)
            except Exception:
                corners = None
            if corners is not None:
                for corner in corners:
                    cx = float(corner[0])
                    cy = float(corner[1])
                    r, c = costmap.world_to_cell(cx, cy)
                    if not costmap.is_free(r, c, use_inflated=False):
                        return False
    return True


def _recompute_yaw(points_xy: Sequence[_Point2]) -> Path:
    """由相邻点方向重算 yaw，末点沿用上一段航向。"""
    n = len(points_xy)
    if n == 0:
        return []
    if n == 1:
        x, y = points_xy[0]
        return [(float(x), float(y), 0.0)]

    out: Path = []
    for i in range(n):
        x, y = points_xy[i]
        if i < n - 1:
            x2, y2 = points_xy[i + 1]
            yaw = atan2(float(y2) - float(y), float(x2) - float(x))
        else:
            yaw = out[-1][2]
        out.append((float(x), float(y), float(yaw)))
    return out


def smooth_path(
    path: Sequence[PathPoint],
    costmap,
    vehicle: Optional[VehicleSpec] = None,
    max_skip: int = 25,
) -> Path:
    """短程捷径平滑。

    参数:
        path: 原始路径 [(x, y, yaw), ...]。
        costmap: Costmap2D，碰撞检查基于 inflated 层。
        vehicle: 可选车辆参数，提供时追加 footprint 角点检查。
        max_skip: 单次最多向前跳过的点数（控制“短程”窗口与耗时）。

    返回:
        平滑后的 Path；起终点保持不变；无碰撞捷径被采纳后点数减少。
    """
    if not path:
        return []

    pts: List[_Point2] = [(float(p[0]), float(p[1])) for p in path]
    n = len(pts)
    if n < 3:
        return _recompute_yaw(pts)

    # 贪心跳点：从起点出发，尽量连到窗口内最远的无碰撞点
    keep_idx: List[int] = [0]
    i = 0
    while i < n - 1:
        farthest = i + 1
        upper = min(n - 1, i + max_skip)
        for j in range(upper, i, -1):
            if _segment_collision_free(costmap, pts[i], pts[j], vehicle=vehicle):
                farthest = j
                break
        keep_idx.append(farthest)
        i = farthest

    smoothed_xy = [pts[k] for k in keep_idx]
    return _recompute_yaw(smoothed_xy)


def path_is_collision_free(
    path: Sequence[PathPoint],
    costmap,
    vehicle: Optional[VehicleSpec] = None,
) -> bool:
    """整条路径逐段碰撞检查（供测试与管线自检）。"""
    if not path:
        return True
    if len(path) == 1:
        row, col = costmap.world_to_cell(float(path[0][0]), float(path[0][1]))
        return costmap.is_free(row, col, use_inflated=True)

    for a, b in zip(path[:-1], path[1:]):
        if not _segment_collision_free(
            costmap,
            (float(a[0]), float(a[1])),
            (float(b[0]), float(b[1])),
            vehicle=vehicle,
        ):
            return False
    return True
