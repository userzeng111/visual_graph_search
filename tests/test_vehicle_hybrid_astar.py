"""车辆 footprint Hybrid A* 测试。

覆盖：
- 空地图两点可达
- 中间墙阻挡时失败或绕行
- 障碍旁 footprint 不能“贴穿”
"""

from __future__ import annotations

import math
import unittest

import numpy as np

from pcd_nav.hybrid_astar_vehicle import HybridAStarVehicle
from pcd_nav.types import Costmap2D, VehicleSpec
from pcd_nav.vehicle import footprint_cells, is_pose_free, pose_key


def _make_empty_costmap(rows: int = 80, cols: int = 80, res: float = 0.1) -> Costmap2D:
    """构造全 0 空闲代价地图。"""
    arr = np.zeros((rows, cols), dtype=np.uint8)
    return Costmap2D(occupancy=arr, inflated=arr.copy(), origin=(0.0, 0.0), resolution=res)


def _make_wall_costmap(
    rows: int = 80,
    cols: int = 80,
    res: float = 0.1,
    wall_col: int = 40,
    gap_row: int | None = None,
    gap_half: int = 4,
) -> Costmap2D:
    """构造带竖直矩形墙的地图。

    gap_row 为 None 时墙完全阻断；否则在 gap_row 附近留出缺口。
    """
    arr = np.zeros((rows, cols), dtype=np.uint8)
    if gap_row is None:
        arr[:, wall_col] = 1
    else:
        for r in range(rows):
            if abs(r - gap_row) > gap_half:
                arr[r, wall_col] = 1
    return Costmap2D(occupancy=arr, inflated=arr.copy(), origin=(0.0, 0.0), resolution=res)


class VehicleFootprintTests(unittest.TestCase):
    def setUp(self) -> None:
        self.costmap = _make_empty_costmap()
        # 默认车：2.0m × 1.0m，最小转弯半径 4.0m
        self.vehicle = VehicleSpec(length=2.0, width=1.0, min_turn_radius=4.0)

    def test_footprint_cells_covers_rectangular_area(self) -> None:
        """正朝向 footprint 应覆盖约 length/res × width/res 个格。"""
        cells = footprint_cells(self.costmap, x=4.0, y=4.0, yaw=0.0, vehicle=self.vehicle)
        # 2.0m × 1.0m @ 0.1m → 约 20×10=200 格（含边界采样，允许一定冗余）
        self.assertGreater(len(cells), 150)
        self.assertLess(len(cells), 400)
        # 中心格必在集合内
        r, c = self.costmap.world_to_cell(4.0, 4.0)
        self.assertIn((r, c), cells)

    def test_is_pose_free_empty_map(self) -> None:
        """空地图中心位姿应无碰撞。"""
        self.assertTrue(
            is_pose_free(self.costmap, 4.0, 4.0, 0.0, self.vehicle, use_inflated=True)
        )

    def test_is_pose_free_hits_obstacle(self) -> None:
        """车体压到障碍格时应判碰撞。"""
        arr = np.zeros((80, 80), dtype=np.uint8)
        arr[40, 45] = 1  # (x=4.55, y=4.05) 附近
        cm = Costmap2D(occupancy=arr, inflated=arr.copy(), origin=(0.0, 0.0), resolution=0.1)
        # 车体中心在 (4.5, 4.0)，长 2m，应覆盖到 x=5.5，压到 col=45
        self.assertFalse(
            is_pose_free(cm, 4.5, 4.0, 0.0, self.vehicle, use_inflated=True)
        )

    def test_pose_key_discretization(self) -> None:
        """pose_key 应把邻近连续状态映射到同一离散键。"""
        k1 = pose_key(1.001, 2.002, 0.05, xy_res=0.1, heading_bins=16)
        k2 = pose_key(1.009, 2.008, 0.05, xy_res=0.1, heading_bins=16)
        self.assertEqual(k1, k2)
        # 不同航向桶应不同
        k3 = pose_key(1.0, 2.0, math.pi, xy_res=0.1, heading_bins=16)
        self.assertNotEqual(k1[2], k3[2])


class HybridAStarVehiclePlanTests(unittest.TestCase):
    def setUp(self) -> None:
        self.planner = HybridAStarVehicle()
        self.vehicle = VehicleSpec(length=2.0, width=1.0, min_turn_radius=4.0)

    def test_empty_map_two_points_reachable(self) -> None:
        """空地图上两点应能规划出路径。"""
        costmap = _make_empty_costmap(rows=100, cols=100)
        start = (1.5, 1.5)
        goal = (8.0, 8.0)
        path = self.planner.plan(
            costmap, start, goal, self.vehicle,
            heading_bins=16, step_size=0.35, allow_reverse=False,
        )
        self.assertTrue(path, "空地图应规划成功")
        # 起终点位置误差在容差内
        sx, sy = path[0][0], path[0][1]
        gx, gy = path[-1][0], path[-1][1]
        self.assertLess(math.hypot(sx - start[0], sy - start[1]), 1e-6)
        self.assertLess(math.hypot(gx - goal[0], gy - goal[1]), 0.25 + 1e-6)
        # 路径上每一点 footprint 均无碰撞
        for (x, y, yaw) in path:
            self.assertTrue(
                is_pose_free(costmap, x, y, yaw, self.vehicle, use_inflated=True),
                f"路径点 ({x:.2f},{y:.2f},{yaw:.2f}) 发生碰撞",
            )

    def test_full_wall_blocks(self) -> None:
        """竖直墙完全阻断时应规划失败（返回空路径）。"""
        costmap = _make_wall_costmap(rows=100, cols=100, wall_col=50, gap_row=None)
        start = (1.5, 5.0)
        goal = (8.0, 5.0)
        path = self.planner.plan(
            costmap, start, goal, self.vehicle,
            heading_bins=16, step_size=0.35, max_expansions=50_000,
        )
        self.assertEqual(path, [], "完全阻断应失败")

    def test_wall_with_gap_should_reach_or_fail_cleanly(self) -> None:
        """带缺口的墙：应能绕行通过，或干净地返回 []（不得碰撞穿墙）。"""
        costmap = _make_wall_costmap(
            rows=100, cols=100, wall_col=50, gap_row=50, gap_half=6
        )
        start = (1.5, 5.0)
        goal = (8.0, 5.0)
        path = self.planner.plan(
            costmap, start, goal, self.vehicle,
            heading_bins=16, step_size=0.35, max_expansions=80_000,
        )
        if path:
            # 成功则路径必须全程无碰撞
            for (x, y, yaw) in path:
                self.assertTrue(
                    is_pose_free(costmap, x, y, yaw, self.vehicle, use_inflated=True),
                    f"绕行路径点 ({x:.2f},{y:.2f},{yaw:.2f}) 发生碰撞",
                )
            # 终点接近目标
            gx, gy = path[-1][0], path[-1][1]
            self.assertLess(math.hypot(gx - goal[0], gy - goal[1]), 0.25 + 1e-6)

    def test_footprint_cannot_clip_through_adjacent_obstacle(self) -> None:
        """障碍旁 footprint 不能“贴穿”：质心自由但车体压障碍的位姿应被拒。"""
        arr = np.zeros((80, 80), dtype=np.uint8)
        # 在车头前方右侧放一排障碍（正朝向 +x 时车头约在 x+1.0）
        # 中心 (3.0, 4.0)，yaw=0 → 覆盖 x∈[2,4], y∈[3.5,4.5]
        # 障碍放在 (3.8, 4.4) 附近，质心格 (3.0,4.0) 仍自由
        arr[44, 38] = 1
        cm = Costmap2D(occupancy=arr, inflated=arr.copy(), origin=(0.0, 0.0), resolution=0.1)
        vehicle = VehicleSpec(length=2.0, width=1.0, min_turn_radius=4.0)
        # 质心自由
        cr, cc = cm.world_to_cell(3.0, 4.0)
        self.assertTrue(cm.is_free(cr, cc, use_inflated=True))
        # 整车 footprint 判碰撞（不能贴穿）
        self.assertFalse(
            is_pose_free(cm, 3.0, 4.0, 0.0, vehicle, use_inflated=True)
        )
        # 规划器也不应产生贴穿路径：目标放在障碍另一侧
        planner = HybridAStarVehicle()
        path = planner.plan(
            cm, (1.5, 1.5), (6.0, 6.0), vehicle,
            heading_bins=16, step_size=0.35, max_expansions=30_000,
        )
        for (x, y, yaw) in path:
            self.assertTrue(
                is_pose_free(cm, x, y, yaw, vehicle, use_inflated=True),
                f"路径点 ({x:.2f},{y:.2f},{yaw:.2f}) 贴穿障碍",
            )


if __name__ == "__main__":
    unittest.main()
