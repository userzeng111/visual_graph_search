"""共享数据结构：代价地图、车辆参数、路径点。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

# 路径点：(x_m, y_m, yaw_rad)
PathPoint = Tuple[float, float, float]
Path = List[PathPoint]


@dataclass
class Costmap2D:
    """2D 代价地图。

    occupancy: 0=空闲, 1=占据(致命)
    inflated:  0=空闲, 1=膨胀/致命（含车体安全区）
    cost:      可选 0-100 连续代价（0 空闲，100 致命）
    region:    可选区域标签 0=空闲 1=低障 2=车高致命 3=高空(可穿越) 4=膨胀
    origin: 世界坐标系下栅格 (0,0) 角点（米）
    resolution: 格边长（米）
    """

    occupancy: np.ndarray
    inflated: np.ndarray
    origin: Tuple[float, float]
    resolution: float
    frame_id: str = "map"
    cost: Optional[np.ndarray] = None
    region: Optional[np.ndarray] = None

    @property
    def height(self) -> int:
        return int(self.occupancy.shape[0])

    @property
    def width(self) -> int:
        return int(self.occupancy.shape[1])

    @property
    def shape(self) -> Tuple[int, int]:
        return self.height, self.width

    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        """世界坐标 → (row, col)。row 对应 y，col 对应 x。"""
        col = int(np.floor((x - self.origin[0]) / self.resolution))
        row = int(np.floor((y - self.origin[1]) / self.resolution))
        return row, col

    def cell_to_world(self, row: int, col: int) -> Tuple[float, float]:
        """格心世界坐标。"""
        x = self.origin[0] + (col + 0.5) * self.resolution
        y = self.origin[1] + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    def is_free(self, row: int, col: int, use_inflated: bool = True) -> bool:
        if not self.in_bounds(row, col):
            return False
        grid = self.inflated if use_inflated else self.occupancy
        return int(grid[row, col]) == 0

    def free_ratio(self, use_inflated: bool = True) -> float:
        grid = self.inflated if use_inflated else self.occupancy
        total = grid.size
        if total == 0:
            return 0.0
        return float(np.count_nonzero(grid == 0)) / float(total)

    def nearest_free_cell(
        self, row: int, col: int, max_radius_cells: int = 20, use_inflated: bool = True
    ) -> Optional[Tuple[int, int]]:
        """在邻域内吸附到最近空闲格。"""
        if self.is_free(row, col, use_inflated=use_inflated):
            return row, col
        h, w = self.shape
        for r in range(1, max_radius_cells + 1):
            candidates = []
            for dr in range(-r, r + 1):
                for dc in range(-r, r + 1):
                    if max(abs(dr), abs(dc)) != r:
                        continue
                    rr, cc = row + dr, col + dc
                    if self.is_free(rr, cc, use_inflated=use_inflated):
                        candidates.append((rr, cc, dr * dr + dc * dc))
            if candidates:
                candidates.sort(key=lambda item: item[2])
                return candidates[0][0], candidates[0][1]
        return None


@dataclass
class VehicleSpec:
    """车辆 footprint 与运动学参数（演示级简化模型）。"""

    length: float = 2.0
    width: float = 1.0
    wheelbase: float = 1.5
    max_steer: float = 0.6
    min_turn_radius: float = 4.0
    height: float = 1.5
    safety_margin: float = 0.2
    # 头碰余量：致命层上界 = height + headroom_h
    headroom_h: float = 0.50
    # 分层区域阈值（相对地面，米）
    low_obstacle_h: float = 0.30
    # 车高以下均为致命体（含 low 之上的车体层）
    footprint_x: Tuple[float, float] = field(default_factory=lambda: (-1.0, 1.0))
    footprint_y: Tuple[float, float] = field(default_factory=lambda: (-0.5, 0.5))

    def __post_init__(self) -> None:
        # 以几何中心为原点的默认矩形 footprint
        half_l = self.length / 2.0
        half_w = self.width / 2.0
        self.footprint_x = (-half_l, half_l)
        self.footprint_y = (-half_w, half_w)

    @property
    def lethal_height(self) -> float:
        """致命高度上界：车高 + 头碰余量。"""
        return float(self.height) + float(self.headroom_h)

    @property
    def inflation_radius(self) -> float:
        """车体半宽包络 + 安全裕度。"""
        half = 0.5 * max(float(self.length), float(self.width))
        return half + self.safety_margin

    def footprint_corners(self, x: float, y: float, yaw: float) -> np.ndarray:
        """返回 4 个角点 (4,2)。"""
        c, s = np.cos(yaw), np.sin(yaw)
        x0, x1 = self.footprint_x
        y0, y1 = self.footprint_y
        local = np.array(
            [
                [x0, y0],
                [x0, y1],
                [x1, y1],
                [x1, y0],
            ],
            dtype=np.float64,
        )
        rot = np.array([[c, -s], [s, c]], dtype=np.float64)
        return local @ rot.T + np.array([x, y], dtype=np.float64)


@dataclass
class PipelineConfig:
    """端到端管线配置。"""

    resolution: float = 0.20
    voxel_size: float = 0.15
    # 相对地面高度带（RANSAC/局部地面），替代绝对 z
    z_min: float = 0.25
    z_max: float = 1.80
    ground_z: float = 0.25
    use_ransac_ground: bool = True
    # 地面：体素切块 → 贴近 XY 的单一局部平面
    ground_voxel_xy: float = 2.0
    ground_low_percentile: float = 15.0
    ground_inlier: float = 0.15
    ground_min_normal_z: float = 0.92
    # full=全流程无弹窗 | debug=VTK 分步可视化
    pipeline_mode: str = "full"
    ransac_iters: int = 300
    ransac_inlier: float = 0.20
    min_points_per_cell: int = 1
    opening_radius_cells: int = 1
    inflate: bool = True
    planner: str = "hybrid"  # hybrid=默认 footprint | grid=膨胀图 A*
    heading_bins: int = 16
    allow_reverse: bool = False
    step_size: float = 0.35
    goal_tol_xy: float = 0.25
    time_limit_s: float = 6.0
    max_expansions: int = 250_000
    vehicle: VehicleSpec = field(default_factory=VehicleSpec)
    maps_dir: str = "PCD/maps"

    def with_overrides(self, **kwargs) -> "PipelineConfig":
        data = self.__dict__.copy()
        for key, value in kwargs.items():
            if value is None:
                continue
            data[key] = value
        vehicle = data.pop("vehicle", self.vehicle)
        cfg = PipelineConfig(**{k: v for k, v in data.items() if k in PipelineConfig.__dataclass_fields__})
        cfg.vehicle = vehicle
        return cfg


def path_to_array(path: Sequence[PathPoint]) -> np.ndarray:
    if not path:
        return np.zeros((0, 3), dtype=np.float64)
    return np.asarray(path, dtype=np.float64)


def path_length(path: Sequence[PathPoint]) -> float:
    arr = path_to_array(path)
    if arr.shape[0] < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(arr[:, :2], axis=0), axis=1)))
