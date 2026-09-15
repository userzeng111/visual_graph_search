"""膨胀图上的快速栅格 A*（点机器人）。

用于车辆导航的全局路径：先按车体对角线包络膨胀，再在膨胀图上搜点路径。
比 footprint Hybrid A* 快几个数量级，适合大地图与交互 UI。
"""

from __future__ import annotations

import heapq
from math import hypot
from typing import List, Optional, Tuple

import numpy as np

from pcd_nav.types import Costmap2D, Path


def plan_grid_astar(
    costmap: Costmap2D,
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    use_inflated: bool = True,
    allow_diagonal: bool = True,
    max_expansions: int = 500_000,
) -> Path:
    """在空闲栅格上 A* 规划，返回带航向的路径 [(x,y,yaw), ...]。失败返回 []。"""
    if costmap is None:
        return []

    grid = costmap.inflated if use_inflated else costmap.occupancy
    free = np.asarray(grid) == 0

    sr, sc = costmap.world_to_cell(float(start_xy[0]), float(start_xy[1]))
    gr, gc = costmap.world_to_cell(float(goal_xy[0]), float(goal_xy[1]))

    def nearest_free(r: int, c: int) -> Optional[Tuple[int, int]]:
        if 0 <= r < free.shape[0] and 0 <= c < free.shape[1] and free[r, c]:
            return r, c
        # 小邻域吸附
        for rad in range(1, 25):
            best = None
            best_d = None
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    if max(abs(dr), abs(dc)) != rad:
                        continue
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < free.shape[0] and 0 <= cc < free.shape[1] and free[rr, cc]:
                        d = dr * dr + dc * dc
                        if best_d is None or d < best_d:
                            best = (rr, cc)
                            best_d = d
            if best is not None:
                return best
        return None

    s = nearest_free(sr, sc)
    g = nearest_free(gr, gc)
    if s is None or g is None:
        return []

    if allow_diagonal:
        neighbors = (
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414),
        )
    else:
        neighbors = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0))

    h, w = free.shape

    def heuristic(r: int, c: int) -> float:
        return hypot(r - g[0], c - g[1])

    open_heap = [(heuristic(s[0], s[1]), 0.0, s[0], s[1], None)]
    best_g = {s: 0.0}
    came = {}
    expansions = 0

    while open_heap and expansions < max_expansions:
        _f, gcost, r, c, _ = heapq.heappop(open_heap)
        if gcost > best_g.get((r, c), float("inf")) + 1e-12:
            continue
        if (r, c) == g:
            # 回溯
            cells = [(r, c)]
            while (r, c) in came:
                r, c = came[(r, c)]
                cells.append((r, c))
            cells.reverse()
            return _cells_to_path(costmap, cells)

        expansions += 1
        for dr, dc, wgt in neighbors:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w and free[nr, nc]):
                continue
            # 对角移动时禁止穿角
            if dr != 0 and dc != 0:
                if not (free[r + dr, c] and free[r, c + dc]):
                    continue
            ng = gcost + wgt
            if ng >= best_g.get((nr, nc), float("inf")) - 1e-12:
                continue
            best_g[(nr, nc)] = ng
            came[(nr, nc)] = (r, c)
            heapq.heappush(open_heap, (ng + heuristic(nr, nc), ng, nr, nc, None))

    return []


def _cells_to_path(costmap: Costmap2D, cells: List[Tuple[int, int]]) -> Path:
    """栅格序列 → 世界坐标路径，并估计航向。"""
    pts = [costmap.cell_to_world(r, c) for r, c in cells]
    path: Path = []
    for i, (x, y) in enumerate(pts):
        if i + 1 < len(pts):
            yaw = float(np.arctan2(pts[i + 1][1] - y, pts[i + 1][0] - x))
        elif i > 0:
            yaw = float(np.arctan2(y - pts[i - 1][1], x - pts[i - 1][0]))
        else:
            yaw = 0.0
        path.append((float(x), float(y), yaw))
    return path
