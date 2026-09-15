"""带车辆 footprint 的 Hybrid A* 规划器。

状态为连续 (x, y, yaw)，闭集用离散 pose_key 去重；
运动原语按 heading_bins 离散航向、前进 step_size，转向曲率受
VehicleSpec.min_turn_radius 约束；碰撞检测使用 is_pose_free（膨胀图优先）。
"""

from __future__ import annotations

import heapq
import time
from math import atan2, cos, hypot, pi, sin
from typing import List, Optional, Tuple

from pcd_nav.types import Costmap2D, Path, PathPoint, VehicleSpec
from pcd_nav.vehicle import is_pose_free, pose_key

# 倒车代价惩罚系数（allow_reverse=True 时生效）
_REVERSE_COST_SCALE = 1.5


class HybridAStarVehicle:
    """车辆 footprint Hybrid A* 规划器。"""

    def plan(
        self,
        costmap: Costmap2D,
        start_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
        vehicle: VehicleSpec,
        heading_bins: int = 16,
        step_size: float = 0.35,
        allow_reverse: bool = False,
        max_expansions: int = 400_000,
        time_limit_s: float = 8.0,
    ) -> Path:
        """从 start_xy 规划到 goal_xy，返回 [(x, y, yaw), ...]；失败返回 []。

        - 初始航向：由起点指向目标。
        - 到达判据：位置误差 <= goal_tol_xy（忽略终点 yaw）。
        - 碰撞：footprint 在 inflated 图上不得有致命格。
        """
        sx, sy = float(start_xy[0]), float(start_xy[1])
        gx, gy = float(goal_xy[0]), float(goal_xy[1])

        # 与 PipelineConfig.goal_tol_xy 默认值保持一致
        goal_tol_xy = 0.25
        heading_bins = max(int(heading_bins), 1)
        xy_res = float(costmap.resolution)

        # 初始航向朝向目标；起点即终点时航向无实际影响
        if hypot(gx - sx, gy - sy) < 1e-9:
            yaw0 = 0.0
        else:
            yaw0 = atan2(gy - sy, gx - sx)

        # 起点碰撞检测：footprint 对原始占据栅格，避免双重膨胀
        if not is_pose_free(costmap, sx, sy, yaw0, vehicle, use_inflated=False):
            return []

        # 节点池：(x, y, yaw, parent_idx)；parent=-1 表示根
        nodes: List[Tuple[float, float, float, int]] = [(sx, sy, yaw0, -1)]
        start_key = pose_key(sx, sy, yaw0, xy_res, heading_bins)
        # 离散键 → 该键下最小 g
        best_g = {start_key: 0.0}

        # 堆元素：(f, g, node_idx)
        open_heap: List[Tuple[float, float, int]] = []
        h0 = hypot(gx - sx, gy - sy)
        heapq.heappush(open_heap, (h0, 0.0, 0))

        # 运动原语：转向 ∈ {-1, 0, +1}，曲率 = steer / min_turn_radius
        steers = (-1, 0, 1)
        directions = (1.0,)
        if allow_reverse:
            directions = (1.0, -1.0)

        min_turn_radius = max(float(vehicle.min_turn_radius), 1e-6)
        expansions = 0
        t_start = time.perf_counter()

        while open_heap and expansions < max_expansions:
            if time_limit_s is not None and (time.perf_counter() - t_start) > time_limit_s:
                break
            _f, g, idx = heapq.heappop(open_heap)
            x, y, yaw, _parent = nodes[idx]

            # 惰性删除：g 非最优则跳过
            key = pose_key(x, y, yaw, xy_res, heading_bins)
            if g > best_g.get(key, float("inf")) + 1e-9:
                continue

            # 到达检测：位置容差内即成功（忽略终点航向）
            if hypot(x - gx, y - gy) <= goal_tol_xy:
                return self._reconstruct(nodes, idx)

            expansions += 1

            for direction in directions:
                for steer in steers:
                    nx, ny, nyaw = self._apply_primitive(
                        x, y, yaw,
                        steer=steer,
                        direction=direction,
                        step_size=step_size,
                        min_turn_radius=min_turn_radius,
                    )

                    # footprint 碰撞检测：对原始占据栅格
                    if not is_pose_free(
                        costmap, nx, ny, nyaw, vehicle, use_inflated=False
                    ):
                        continue

                    # 代价：弧长（≈step_size），倒车加惩罚
                    step_cost = step_size
                    if direction < 0.0:
                        step_cost *= _REVERSE_COST_SCALE
                    ng = g + step_cost

                    nkey = pose_key(nx, ny, nyaw, xy_res, heading_bins)
                    if ng >= best_g.get(nkey, float("inf")) - 1e-12:
                        continue
                    best_g[nkey] = ng
                    nodes.append((nx, ny, nyaw, idx))
                    h = hypot(gx - nx, gy - ny)
                    heapq.heappush(open_heap, (ng + h, ng, len(nodes) - 1))

        # 扩展耗尽或超过上限仍未到达
        return []

    @staticmethod
    def _apply_primitive(
        x: float,
        y: float,
        yaw: float,
        steer: int,
        direction: float,
        step_size: float,
        min_turn_radius: float,
    ) -> Tuple[float, float, float]:
        """按恒曲率弧线推进一步。

        - steer=0：直线
        - steer=±1：曲率 κ = ±1 / min_turn_radius（受最小转弯半径约束）
        - direction=+1 前进；-1 倒车（带符号弧长）
        """
        s = direction * step_size
        if steer == 0:
            nx = x + s * cos(yaw)
            ny = y + s * sin(yaw)
            return nx, ny, yaw

        curvature = float(steer) / min_turn_radius
        dtheta = s * curvature
        nyaw = yaw + dtheta
        # 弧长积分：∫ v·cos/ sin(yaw + κ v t) dt
        nx = x + (sin(nyaw) - sin(yaw)) / curvature
        ny = y - (cos(nyaw) - cos(yaw)) / curvature
        return nx, ny, nyaw

    @staticmethod
    def _reconstruct(
        nodes: List[Tuple[float, float, float, int]], goal_idx: int
    ) -> Path:
        """从终点沿 parent 回溯到起点，返回正向路径。"""
        path: List[PathPoint] = []
        i = goal_idx
        while i >= 0:
            x, y, yaw, parent = nodes[i]
            path.append((x, y, yaw))
            i = parent
        path.reverse()
        return path
