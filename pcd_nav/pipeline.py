"""端到端导航管线：PCD → 代价地图 → Hybrid A* → 平滑 → 可视化。

对并行模块（pcd_loader / costmap / hybrid_astar_vehicle）做兼容 import：
模块尚未就绪时仍可导入本文件，调用时返回结构化失败结果。
"""

from __future__ import annotations

import os
import time
import traceback
from collections import deque
from typing import List, Optional, Sequence, Tuple

import numpy as np

from pcd_nav.types import (
    Costmap2D,
    Path,
    PathPoint,
    PipelineConfig,
    VehicleSpec,
    path_length,
)

# ---------------------------------------------------------------------------
# 兼容 import：并行代理模块可能尚未落盘
# ---------------------------------------------------------------------------

try:
    from pcd_nav.pcd_loader import (
        estimate_local_ground_plane,
        filter_relative_obstacles,
        height_band_filter,
        load_pcd_points,
        ransac_ground_plane,
        remove_ground,
        voxel_downsample,
    )
except ImportError:  # pragma: no cover
    load_pcd_points = None
    voxel_downsample = None
    height_band_filter = None
    remove_ground = None
    ransac_ground_plane = None
    filter_relative_obstacles = None
    estimate_local_ground_plane = None

try:
    from pcd_nav.costmap import (
        build_costmap,
        build_regional_costmap,
        normalize_ground_to_zero,
    )
except ImportError:  # pragma: no cover
    build_costmap = None
    build_regional_costmap = None
    normalize_ground_to_zero = None

try:
    from pcd_nav.hybrid_astar_vehicle import HybridAStarVehicle
except ImportError:  # pragma: no cover
    HybridAStarVehicle = None

try:
    from pcd_nav.grid_astar import plan_grid_astar
except ImportError:  # pragma: no cover
    plan_grid_astar = None

try:
    from pcd_nav.smooth import path_is_collision_free, smooth_path
except ImportError:  # pragma: no cover
    smooth_path = None
    path_is_collision_free = None

try:
    from pcd_nav.viz import save_costmap_png, show_path_open3d
except ImportError:  # pragma: no cover
    save_costmap_png = None
    show_path_open3d = None


XY = Tuple[float, float]


# ---------------------------------------------------------------------------
# 起终点自动选取
# ---------------------------------------------------------------------------

def _largest_free_component(costmap, use_inflated: bool = True) -> List[Tuple[int, int]]:
    """返回最大空闲连通分量的 (row, col) 列表（优先 scipy 4 连通标注）。"""
    grid = costmap.inflated if use_inflated else costmap.occupancy
    free = np.asarray(grid) == 0
    if not free.any():
        return []

    try:
        from scipy import ndimage

        labeled, num = ndimage.label(free)
        if num <= 0:
            return []
        # 跳过标签 0（背景）
        counts = np.bincount(labeled.ravel())
        counts[0] = 0
        best_label = int(np.argmax(counts))
        if best_label == 0 or counts[best_label] == 0:
            return []
        rows, cols = np.where(labeled == best_label)
        return list(zip(rows.tolist(), cols.tolist()))
    except Exception:
        pass

    # 回退：纯 Python BFS（大图较慢）
    h, w = free.shape
    visited = np.zeros((h, w), dtype=bool)
    best: List[Tuple[int, int]] = []
    for r0 in range(h):
        for c0 in range(w):
            if not free[r0, c0] or visited[r0, c0]:
                continue
            q = deque()
            q.append((r0, c0))
            visited[r0, c0] = True
            comp: List[Tuple[int, int]] = [(r0, c0)]
            while q:
                r, c = q.popleft()
                for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < h and 0 <= nc < w and free[nr, nc] and not visited[nr, nc]:
                        visited[nr, nc] = True
                        q.append((nr, nc))
                        comp.append((nr, nc))
            if len(comp) > len(best):
                best = comp
    return best


def _bfs_farthest(
    start: Tuple[int, int],
    component_set: set,
    costmap,
) -> Tuple[int, int]:
    """在给定连通集合内 BFS，返回距 start 最远的格。"""
    if start not in component_set:
        return start
    visited = {start}
    q = deque([start])
    farthest = start
    while q:
        node = q.popleft()
        farthest = node
        r, c = node
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (r + dr, c + dc)
            if nb in component_set and nb not in visited:
                visited.add(nb)
                q.append(nb)
    return farthest


def _bfs_distance(
    start: Tuple[int, int],
    component_set: set,
) -> dict:
    """在连通集合内 BFS，返回 {cell: 步数}。"""
    if start not in component_set:
        return {start: 0}
    dist = {start: 0}
    q = deque([start])
    while q:
        node = q.popleft()
        d = dist[node]
        r, c = node
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (r + dr, c + dc)
            if nb in component_set and nb not in dist:
                dist[nb] = d + 1
                q.append(nb)
    return dist


def _clearance_from_obstacles(free_mask: np.ndarray) -> np.ndarray:
    """多源 BFS：每个空闲格到最近非空闲/边界格的距离（格数）。

    用于让自动选点偏好“走廊中央”而非贴墙/贴图边，避免车体 footprint 越界。
    """
    h, w = free_mask.shape
    dist = np.full((h, w), -1, dtype=np.int32)
    q = deque()

    # 非空闲格与地图虚拟边界作为源（距离 0）
    for r in range(h):
        for c in range(w):
            if not free_mask[r, c]:
                dist[r, c] = 0
                q.append((r, c))
    # 把图边外侧视作障碍：空闲但贴边的格从 1 开始
    for r in range(h):
        for c in (0, w - 1):
            if free_mask[r, c] and dist[r, c] < 0:
                dist[r, c] = 1
                q.append((r, c))
    for c in range(w):
        for r in (0, h - 1):
            if free_mask[r, c] and dist[r, c] < 0:
                dist[r, c] = 1
                q.append((r, c))

    while q:
        r, c = q.popleft()
        d = dist[r, c]
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and dist[nr, nc] < 0:
                dist[nr, nc] = d + 1
                q.append((nr, nc))
    return dist


def auto_pick_goals(costmap, use_inflated: bool = True, min_clearance_cells: int = 3) -> Tuple[XY, XY]:
    """在最大空闲连通分量上自动取相距较远的两点。

    算法：
    1. 取最大空闲连通分量；
    2. 计算到障碍/图边的间隙，过滤出间隙 >= min_clearance_cells 的“内点”
       （为空时退回全部空闲格）；
    3. 任意内点 BFS 取最远点 A，再从 A BFS 取最远点 B（直径 2 近似）。

    返回世界坐标 ((x1,y1), (x2,y2))。无空闲格时返回 origin 附近退化点。
    """
    grid = costmap.inflated if use_inflated else costmap.occupancy
    free_mask = np.asarray(grid) == 0
    comp = _largest_free_component(costmap, use_inflated=use_inflated)
    if len(comp) < 2:
        ox, oy = float(costmap.origin[0]), float(costmap.origin[1])
        res = float(costmap.resolution)
        return (ox + res, oy + res), (ox + 2 * res, oy + res)

    comp_set = set(comp)
    clearance = _clearance_from_obstacles(free_mask)

    # 优先在高间隙内点中选直径端点
    interior = [cell for cell in comp if clearance[cell] >= int(min_clearance_cells)]
    if len(interior) < 2:
        # 间隙阈值过严时按间隙降序放宽
        ranked = sorted(comp, key=lambda cell: int(clearance[cell]), reverse=True)
        interior = ranked[: max(2, min(len(ranked), max(8, len(ranked) // 10)))]

    interior_set = set(interior)
    a_cell = interior[0]
    b_cell = _bfs_farthest(a_cell, interior_set, costmap)
    # 从 b 出发的距离场，取约 45% 直径处作为终点，避免超远规划耗尽扩展
    dist_from_b = _bfs_distance(b_cell, interior_set)
    max_d = max(dist_from_b.values()) if dist_from_b else 0
    if max_d >= 4:
        # 限制绝对距离，避免超远目标导致车辆 Hybrid A* 扩展爆炸
        # 默认约 40m（分辨率 0.1 时 400 格，0.2 时 200 格）
        cap_cells = int(40.0 / max(costmap.resolution, 1e-6))
        target_d = min(max_d * 0.45, float(cap_cells))
        c_cell = min(
            dist_from_b.items(),
            key=lambda item: (abs(item[1] - target_d), -item[1]),
        )[0]
    else:
        c_cell = _bfs_farthest(b_cell, interior_set, costmap)
    p1 = costmap.cell_to_world(b_cell[0], b_cell[1])
    p2 = costmap.cell_to_world(c_cell[0], c_cell[1])
    return (float(p1[0]), float(p1[1])), (float(p2[0]), float(p2[1]))


def _snap_to_free(
    costmap,
    xy: XY,
    use_inflated: bool = True,
    max_radius_cells: int = 40,
) -> Optional[XY]:
    """把世界坐标吸附到最近空闲格心；失败返回 None。"""
    row, col = costmap.world_to_cell(float(xy[0]), float(xy[1]))
    snapped = costmap.nearest_free_cell(
        row, col, max_radius_cells=max_radius_cells, use_inflated=use_inflated
    )
    if snapped is None:
        return None
    wx, wy = costmap.cell_to_world(snapped[0], snapped[1])
    return float(wx), float(wy)


def _snap_to_pose_free(
    costmap,
    xy: XY,
    vehicle: VehicleSpec,
    max_radius_cells: int = 60,
) -> Optional[XY]:
    """吸附到最近「车辆 footprint 位姿可行」的空闲格心。

    在若无 vehicle 模块或检查失败时，回退到普通空闲格吸附。
    """
    try:
        from pcd_nav.vehicle import is_pose_free
    except ImportError:
        return _snap_to_free(costmap, xy, use_inflated=True, max_radius_cells=max_radius_cells)

    row, col = costmap.world_to_cell(float(xy[0]), float(xy[1]))
    # 候选航向：对齐轴 + 朝向地图中心，覆盖走廊纵横两种走向
    ox = costmap.origin[0] + costmap.width * costmap.resolution * 0.5
    oy = costmap.origin[1] + costmap.height * costmap.resolution * 0.5
    yaw_center = float(np.arctan2(oy - float(xy[1]), ox - float(xy[0])))
    yaws = (0.0, np.pi / 2, np.pi, -np.pi / 2, yaw_center)

    def pose_ok(r: int, c: int) -> bool:
        if not costmap.is_free(r, c, use_inflated=False):
            return False
        wx, wy = costmap.cell_to_world(r, c)
        for yaw in yaws:
            try:
                if is_pose_free(costmap, wx, wy, float(yaw), vehicle, use_inflated=False):
                    return True
            except Exception:
                continue
        return False

    if pose_ok(row, col):
        wx, wy = costmap.cell_to_world(row, col)
        return float(wx), float(wy)

    h, w = costmap.shape
    for radius in range(1, int(max_radius_cells) + 1):
        best = None
        best_d2 = None
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                if max(abs(dr), abs(dc)) != radius:
                    continue
                rr, cc = row + dr, col + dc
                if 0 <= rr < h and 0 <= cc < w and pose_ok(rr, cc):
                    d2 = dr * dr + dc * dc
                    if best_d2 is None or d2 < best_d2:
                        best = (rr, cc)
                        best_d2 = d2
        if best is not None:
            wx, wy = costmap.cell_to_world(best[0], best[1])
            return float(wx), float(wy)

    # 位姿吸附失败时退回普通空闲吸附（原始占据栅格）
    return _snap_to_free(costmap, xy, use_inflated=False, max_radius_cells=max_radius_cells)


# ---------------------------------------------------------------------------
# 规划器鸭子类型调用
# ---------------------------------------------------------------------------

def _call_planner(planner, costmap, start_xy, goal_xy, vehicle: VehicleSpec, cfg: PipelineConfig):
    """按约定 API 调用规划器，仅传入对方签名实际接受的关键字。"""
    import inspect

    desired = {
        "heading_bins": cfg.heading_bins,
        "allow_reverse": cfg.allow_reverse,
        "step_size": cfg.step_size,
        "goal_tol_xy": cfg.goal_tol_xy,
    }
    try:
        sig = inspect.signature(planner.plan)
        params = sig.parameters
        accepts_var_kw = any(
            p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values()
        )
        if accepts_var_kw:
            kwargs = desired
        else:
            kwargs = {k: v for k, v in desired.items() if k in params}
    except (TypeError, ValueError):
        # 无法内省时退回保守子集（HybridAStarVehicle 已知接受这些）
        kwargs = {
            "heading_bins": cfg.heading_bins,
            "allow_reverse": cfg.allow_reverse,
            "step_size": cfg.step_size,
        }

    return planner.plan(costmap, start_xy, goal_xy, vehicle, **kwargs)


def _call_build_costmap(points: np.ndarray, cfg: PipelineConfig):
    """按约定 API 构建代价地图。"""
    inflation = float(cfg.vehicle.inflation_radius) if cfg.inflate else 0.0
    opening = int(getattr(cfg, "opening_radius_cells", 1))
    try:
        return build_costmap(
            points,
            resolution=float(cfg.resolution),
            min_points_per_cell=int(cfg.min_points_per_cell),
            inflation_radius=inflation,
            opening_radius_cells=opening,
        )
    except TypeError:
        return build_costmap(
            points,
            float(cfg.resolution),
            int(cfg.min_points_per_cell),
            inflation,
        )


# ---------------------------------------------------------------------------
# 主管线
# ---------------------------------------------------------------------------

def run_pipeline(
    pcd_path,
    start_xy: Optional[XY],
    goal_xy: Optional[XY],
    cfg: PipelineConfig,
    smooth: bool = True,
    show: bool = False,
    save_png: Optional[str] = None,
    via_points: Optional[Sequence[XY]] = None,
) -> dict:
    """端到端：读 PCD → RANSAC 地面/相对高度 → 代价地图 → 分段规划 → 平滑。

    via_points: 顺序经过的中间点列表；完整序列为 start → vias… → goal。
    """
    t0 = time.perf_counter()
    result = {
        "path": [],
        "length_m": 0.0,
        "elapsed_s": 0.0,
        "costmap": None,
        "free_ratio": 0.0,
        "points_after_filter": 0,
        "success": False,
        "message": "",
        "start_xy": None,
        "goal_xy": None,
        "via_xy": [],
        "failed_segment": None,
        "ground_plane": None,
    }

    def _fail(msg: str) -> dict:
        result["success"] = False
        if not result["message"]:
            result["message"] = msg
        result["elapsed_s"] = time.perf_counter() - t0
        return result

    try:
        # ---- 依赖检查 ----
        if load_pcd_points is None or build_costmap is None or HybridAStarVehicle is None:
            missing = []
            if load_pcd_points is None:
                missing.append("pcd_loader")
            if build_costmap is None:
                missing.append("costmap")
            if HybridAStarVehicle is None:
                missing.append("hybrid_astar_vehicle")
            return _fail(f"依赖模块未就绪：{', '.join(missing)}")

        pcd_path = os.fspath(pcd_path)
        if not os.path.isfile(pcd_path):
            return _fail(f"PCD 文件不存在：{pcd_path}")

        # ---- 1. 加载与预处理 ----
        points = load_pcd_points(pcd_path)
        points = np.asarray(points, dtype=np.float64)
        if points.size == 0:
            return _fail("点云为空")

        debug = str(getattr(cfg, "pipeline_mode", "full")).lower() == "debug"
        debug_viz = None
        if debug:
            try:
                from pcd_nav import debug_viz as debug_viz
            except ImportError:
                debug_viz = None
            if debug_viz is not None:
                debug_viz.show_cloud(points, title=f"[1] 原始点云 N={len(points)}")

        if voxel_downsample is not None and cfg.voxel_size and cfg.voxel_size > 0:
            points = voxel_downsample(points, cfg.voxel_size)
            if debug and debug_viz is not None:
                debug_viz.show_cloud(
                    points, title=f"[2] 体素降采样 {cfg.voxel_size}m N={len(points)}"
                )

        ground_info = None
        if getattr(cfg, "use_ransac_ground", False) and estimate_local_ground_plane is not None:
            # 体素切块 → 贴近 XY 的单一局部平面
            ground_info = estimate_local_ground_plane(
                points,
                voxel_xy=float(getattr(cfg, "ground_voxel_xy", 2.0)),
                low_percentile=float(getattr(cfg, "ground_low_percentile", 15.0)),
                inlier_threshold=float(getattr(cfg, "ground_inlier", 0.15)),
                min_normal_z=float(getattr(cfg, "ground_min_normal_z", 0.92)),
            )
            a, b, c = ground_info["plane"]
            ratio = ground_info["inlier_ratio"]
            result["ground_plane"] = (a, b, c, ratio)
            result["ground_meta"] = ground_info.get("meta")
            cands = ground_info["candidates"]
            mask = ground_info["candidate_inlier_mask"]
            if debug and debug_viz is not None:
                # 候选地面点 + 拟合平面
                if cands is not None and len(cands) > 0:
                    col = np.zeros((len(cands), 3))
                    col[np.asarray(mask, dtype=bool)] = (0.2, 0.9, 0.3)  # 内点绿
                    col[~np.asarray(mask, dtype=bool)] = (0.9, 0.3, 0.2)  # 外点红
                    debug_viz.show_cloud(
                        cands,
                        colors=col,
                        title=f"[3] 体素地面候选+XY平面 内点{ratio:.1%} 体素{ground_info['meta'].get('voxel_count')}",
                        plane=(a, b, c),
                    )
            # 车高相对该局部平面叠加
            if normalize_ground_to_zero is not None:
                points = normalize_ground_to_zero(points, (a, b, c), local_ground=True)
                veh_h = float(cfg.vehicle.height)
                points = height_band_filter(points, -0.05, max(veh_h + float(getattr(cfg.vehicle, "headroom_h", 0.5)) + 0.5, cfg.z_max))
            else:
                points = filter_relative_obstacles(
                    points,
                    (a, b, c),
                    rel_min=float(cfg.z_min),
                    rel_max=float(cfg.z_max),
                    local_ground=True,
                )
            if debug and debug_viz is not None:
                debug_viz.show_cloud(
                    points,
                    title=f"[4] 地面归零+车高带后 N={len(points)} (车高{cfg.vehicle.height}m 相对平面)",
                )
        else:
            if remove_ground is not None and cfg.ground_z is not None:
                points = remove_ground(points, cfg.ground_z)
            if height_band_filter is not None:
                points = height_band_filter(points, cfg.z_min, cfg.z_max)

        points = np.asarray(points, dtype=np.float64)
        if points.ndim == 1:
            points = points.reshape(1, -1)
        if points.size == 0:
            return _fail("地面/高度过滤后无剩余点")
        result["points_after_filter"] = int(points.shape[0])

        # ---- 2. 分层区域代价地图 ----
        costmap = None
        if build_regional_costmap is not None and getattr(cfg, "use_ransac_ground", False):
            inflation = float(cfg.vehicle.inflation_radius) if cfg.inflate else 0.0
            costmap = build_regional_costmap(
                points,
                resolution=float(cfg.resolution),
                min_points_per_cell=int(cfg.min_points_per_cell),
                inflation_radius=inflation,
                opening_radius_cells=int(getattr(cfg, "opening_radius_cells", 1)),
                vehicle_height=float(cfg.vehicle.height),
                low_obstacle_h=float(getattr(cfg.vehicle, "low_obstacle_h", 0.30)),
                headroom_h=float(getattr(cfg.vehicle, "headroom_h", 0.50)),
            )
        else:
            costmap = _call_build_costmap(points, cfg)
        result["costmap"] = costmap
        result["free_ratio"] = float(costmap.free_ratio(use_inflated=True))
        if debug and debug_viz is not None and costmap is not None:
            # 用 region/occupancy 上色俯视近似：把格心当点
            if getattr(costmap, "region", None) is not None:
                reg = np.asarray(costmap.region)
                rows, cols = np.where(reg > 0)
                if len(rows):
                    xs, ys = [], []
                    for r, c in zip(rows[:: max(1, len(rows)//200000)], cols[:: max(1, len(rows)//200000)]):
                        wx, wy = costmap.cell_to_world(int(r), int(c))
                        xs.append(wx)
                        ys.append(wy)
                    xs = np.asarray(xs)
                    ys = np.asarray(ys)
                    zz = np.zeros_like(xs)
                    sample_reg = reg[rows[:: max(1, len(rows)//200000)], cols[:: max(1, len(rows)//200000)]]
                    col = debug_viz.color_by_label(sample_reg)
                    debug_viz.show_cloud(
                        np.stack([xs, ys, zz], axis=1),
                        colors=col,
                        title="[5] 分层代价地图区域(俯视)",
                    )

        # ---- 3. 路径点序列：start → via… → goal ----
        auto_start: Optional[XY] = None
        auto_goal: Optional[XY] = None
        if start_xy is None or goal_xy is None:
            auto_start, auto_goal = auto_pick_goals(costmap, use_inflated=True)
        use_start = start_xy if start_xy is not None else auto_start
        use_goal = goal_xy if goal_xy is not None else auto_goal

        snapped_start = _snap_to_free(costmap, use_start, use_inflated=True)
        snapped_goal = _snap_to_free(costmap, use_goal, use_inflated=True)
        if snapped_start is None:
            return _fail(f"起点无法吸附到空闲栅格：{use_start}")
        if snapped_goal is None:
            return _fail(f"终点无法吸附到空闲栅格：{use_goal}")
        result["start_xy"] = snapped_start
        result["goal_xy"] = snapped_goal

        vias: List[XY] = []
        for vp in via_points or []:
            snapped = _snap_to_free(costmap, vp, use_inflated=True)
            if snapped is None:
                return _fail(f"中间点无法吸附到空闲栅格：{vp}")
            vias.append(snapped)
        result["via_xy"] = vias

        chain: List[XY] = [snapped_start] + list(vias) + [snapped_goal]

        # ---- 4. 分段规划：默认 Hybrid，失败回退栅格 A* ----
        planner_name = str(getattr(cfg, "planner", "hybrid")).lower()
        full_path: Path = []
        for seg_i in range(len(chain) - 1):
            a_xy, b_xy = chain[seg_i], chain[seg_i + 1]
            seg = []
            if planner_name in ("hybrid", "footprint") and HybridAStarVehicle is not None:
                planner = HybridAStarVehicle()
                desired = {
                    "heading_bins": cfg.heading_bins,
                    "allow_reverse": cfg.allow_reverse,
                    "step_size": cfg.step_size,
                    "goal_tol_xy": cfg.goal_tol_xy,
                    "time_limit_s": float(getattr(cfg, "time_limit_s", 6.0)),
                    "max_expansions": int(getattr(cfg, "max_expansions", 250_000)),
                }
                try:
                    import inspect

                    sig = inspect.signature(planner.plan)
                    kwargs = {
                        k: v for k, v in desired.items() if k in sig.parameters
                    }
                except (TypeError, ValueError):
                    kwargs = {
                        "heading_bins": cfg.heading_bins,
                        "allow_reverse": cfg.allow_reverse,
                        "step_size": cfg.step_size,
                    }
                seg = list(planner.plan(costmap, a_xy, b_xy, cfg.vehicle, **kwargs) or [])
            if not seg and plan_grid_astar is not None:
                seg = list(
                    plan_grid_astar(costmap, a_xy, b_xy, use_inflated=True) or []
                )
            if not seg:
                result["failed_segment"] = seg_i
                return _fail(
                    f"第 {seg_i + 1}/{len(chain) - 1} 段规划失败："
                    f"({a_xy[0]:.1f},{a_xy[1]:.1f})→({b_xy[0]:.1f},{b_xy[1]:.1f})"
                )
            # 拼接时去掉重复的段起点
            if full_path:
                seg = seg[1:]
            full_path.extend(seg)

        path = full_path
        if not path:
            return _fail("规划结果为空")

        # ---- 5. 平滑 ----
        if smooth and smooth_path is not None:
            try:
                smoothed = smooth_path(path, costmap, cfg.vehicle)
                if smoothed:
                    path = list(smoothed)
            except Exception:
                # 平滑失败不致命，保留原路径
                pass

        result["path"] = path
        result["length_m"] = path_length(path)
        result["success"] = True
        result["message"] = "规划成功"

        # ---- 6. 可视化 ----
        if save_png and save_costmap_png is not None:
            try:
                save_costmap_png(costmap, path, os.fspath(save_png))
            except Exception as exc:
                result["message"] = f"规划成功（PNG 导出失败：{exc}）"

        if show and show_path_open3d is not None:
            try:
                show_path_open3d(points, path, cfg.voxel_size, show=True)
            except Exception:
                pass

    except Exception as exc:  # noqa: BLE001 - 管线统一捕获
        result["message"] = f"管线异常：{exc}"
        result["success"] = False
        # 便于调试时在 verbose 场景查看
        result["traceback"] = traceback.format_exc()

    result["elapsed_s"] = time.perf_counter() - t0
    return result
