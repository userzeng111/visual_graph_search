#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PCD 车辆导航交互式 pygame UI（独立于原 2D 演示 runner.py）。

用法:
    python pcd_nav_ui.py --maps-dir <主仓>/PCD/maps --map-name lio_park_GlobalMap.pcd
    python pcd_nav_ui.py --pcd <path.pcd> --resolution 0.2 --voxel 0.2

操作:
    鼠标左键  设置起点/终点（按当前模式）
    1 / 2     切换到「设起点」/「设终点」
    P         对当前起终点规划
    A         自动选取起终点并规划
    C         清空路径
    F         重算代价地图（改分辨率/车辆后）
    + / -     微调安全裕度并重算膨胀
    ESC/Q     退出
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import pygame

import numpy as np

_ROOT = os.path.dirname(os.path.abspath(__file__))
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from pcd_nav.hybrid_astar_vehicle import HybridAStarVehicle  # noqa: F401 保留导出兼容
from pcd_nav.grid_astar import plan_grid_astar
from pcd_nav.pcd_loader import (
    height_band_filter,
    load_pcd_points,
    remove_ground,
    voxel_downsample,
)
from pcd_nav.costmap import build_costmap
from pcd_nav.pipeline import auto_pick_goals, smooth_path
from pcd_nav.types import Costmap2D, PipelineConfig, VehicleSpec, path_length
from pcd_nav.vehicle import is_pose_free

WIDTH, HEIGHT = 1180, 780
MAP_VIEW = 720
PANEL_X = MAP_VIEW + 24
BG = (12, 15, 22)
PANEL = (28, 32, 42)
TEXT = (230, 235, 245)
ACCENT = (80, 187, 235)
START_C = (93, 220, 128)
GOAL_C = (255, 98, 118)
PATH_C = (255, 207, 64)
FREE_C = (40, 48, 62)
OCC_C = (160, 168, 180)
FOOT_C = (255, 160, 80)


def load_font(size: int):
    """加载中文字体。

    部分 Windows 环境下 pygame.font.match_font 会因注册表异常崩溃，
    因此优先直接打开系统字体文件，失败再退回默认字体。
    """
    candidates = [
        r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\msyhbd.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        r"C:\Windows\Fonts\simsun.ttc",
        r"C:\Windows\Fonts\msyhl.ttc",
    ]
    for path in candidates:
        if os.path.isfile(path):
            try:
                return pygame.font.Font(path, size)
            except Exception:
                continue
    try:
        for name in ("microsoftyaheiui", "microsoftyahei", "simhei", "simsun"):
            path = pygame.font.match_font(name)
            if path:
                return pygame.font.Font(path, size)
    except Exception:
        pass
    return pygame.font.Font(None, size)


class PcdNavUI:
    def __init__(self, pcd_path: str, cfg: PipelineConfig, points=None):
        self.pcd_path = pcd_path
        self.cfg = cfg
        self.points = points
        self.costmap: Costmap2D | None = None
        self.start_xy = None
        self.goal_xy = None
        self.path = []
        self.mode = "start"  # start | goal
        self.message = "加载点云中…"
        self.path_free = None
        self.planner = HybridAStarVehicle()

        pygame.init()
        pygame.display.set_caption("PCD 车辆导航（独立入口）")
        self.screen = pygame.display.set_mode((WIDTH, HEIGHT))
        self.clock = pygame.time.Clock()
        self.font = load_font(16)
        self.small = load_font(13)
        self.title = load_font(22)

        self.map_rect = pygame.Rect(18, 18, MAP_VIEW, MAP_VIEW)
        self._view_scale = 1.0
        self._view_offset = (0.0, 0.0)
        self._map_surface = None
        self._map_surface_key = None
        # 侧栏按钮（不依赖快捷键）
        bw, bh = 360, 36
        bx = PANEL_X + 16
        self.buttons = {
            "start": pygame.Rect(bx, 150, (bw - 8) // 2, bh),
            "goal": pygame.Rect(bx + (bw - 8) // 2 + 8, 150, (bw - 8) // 2, bh),
            "plan": pygame.Rect(bx, 196, (bw - 8) // 2, bh),
            "auto": pygame.Rect(bx + (bw - 8) // 2 + 8, 196, (bw - 8) // 2, bh),
            "clear": pygame.Rect(bx, 242, (bw - 8) // 2, bh),
            "rebuild": pygame.Rect(bx + (bw - 8) // 2 + 8, 242, (bw - 8) // 2, bh),
            "margin_down": pygame.Rect(bx, 288, (bw - 8) // 2, bh),
            "margin_up": pygame.Rect(bx + (bw - 8) // 2 + 8, 288, (bw - 8) // 2, bh),
            "quit": pygame.Rect(bx, 334, bw, bh),
        }
        self.button_labels = {
            "start": "设起点",
            "goal": "设终点",
            "plan": "规划路径",
            "auto": "自动选点",
            "clear": "清空路径",
            "rebuild": "重建地图",
            "margin_down": "裕度 -0.05",
            "margin_up": "裕度 +0.05",
            "quit": "退出",
        }

    # ---------- 数据 ----------
    def prepare_points(self):
        if self.points is None:
            self.points = load_pcd_points(self.pcd_path)
        pts = self.points
        if self.cfg.voxel_size and self.cfg.voxel_size > 0:
            pts = voxel_downsample(pts, self.cfg.voxel_size)
        if self.cfg.ground_z is not None:
            pts = remove_ground(pts, self.cfg.ground_z)
        pts = height_band_filter(pts, self.cfg.z_min, self.cfg.z_max)
        self.filtered = pts
        return pts

    def rebuild_costmap(self):
        inflation = self.cfg.vehicle.inflation_radius if self.cfg.inflate else 0.0
        opening = int(getattr(self.cfg, "opening_radius_cells", 1))
        try:
            self.costmap = build_costmap(
                self.filtered,
                resolution=float(self.cfg.resolution),
                min_points_per_cell=int(self.cfg.min_points_per_cell),
                inflation_radius=inflation,
                opening_radius_cells=opening,
            )
        except TypeError:
            self.costmap = build_costmap(
                self.filtered,
                resolution=float(self.cfg.resolution),
                min_points_per_cell=int(self.cfg.min_points_per_cell),
                inflation_radius=inflation,
            )
        self._map_surface = None
        self._map_surface_key = None
        self._update_view()
        self.message = (
            f"代价地图 {self.costmap.width}x{self.costmap.height}，"
            f"膨胀={inflation:.2f} m，占据空闲={self.costmap.free_ratio(False):.1%}，"
            f"膨胀后空闲={self.costmap.free_ratio(True):.1%}"
        )

    def _update_view(self):
        cm = self.costmap
        if cm is None:
            return
        w_m = cm.width * cm.resolution
        h_m = cm.height * cm.resolution
        scale = min(MAP_VIEW / max(w_m, 1e-6), MAP_VIEW / max(h_m, 1e-6))
        self._view_scale = scale
        ox = self.map_rect.x + (MAP_VIEW - w_m * scale) / 2
        oy = self.map_rect.y + (MAP_VIEW - h_m * scale) / 2
        self._view_offset = (ox, oy)

    def world_to_screen(self, x, y):
        """世界坐标 → 屏幕坐标（与 PNG 俯视图一致：北/大 Y 在上）。"""
        ox, oy = self._view_offset
        cm = self.costmap
        sx = ox + (x - cm.origin[0]) * self._view_scale
        # 屏幕 y 向下，世界 y 向上 → 翻转
        y_up = cm.origin[1] + cm.height * cm.resolution
        sy = oy + (y_up - y) * self._view_scale
        return int(sx), int(sy)

    def screen_to_world(self, sx, sy):
        ox, oy = self._view_offset
        cm = self.costmap
        x = cm.origin[0] + (sx - ox) / self._view_scale
        y_up = cm.origin[1] + cm.height * cm.resolution
        y = y_up - (sy - oy) / self._view_scale
        return x, y

    # ---------- 规划 ----------
    def plan(self):
        if self.costmap is None:
            return
        if self.start_xy is None or self.goal_xy is None:
            self.message = "请先设置起点与终点（或点「自动选点」）"
            return
        t0 = time.perf_counter()
        # 默认用膨胀图栅格 A*，避免大地图 footprint 搜索卡死 UI
        from pcd_nav.grid_astar import plan_grid_astar

        path = list(
            plan_grid_astar(
                self.costmap, self.start_xy, self.goal_xy, use_inflated=True
            )
            or []
        )
        if path:
            try:
                path = smooth_path(path, self.costmap, self.cfg.vehicle) or path
            except Exception:
                pass
        self.path = path
        self.path_free = None
        if path:
            self.path_free = True
            self.message = (
                f"规划成功：长度={path_length(path):.2f} m，点数={len(path)}，"
                f"耗时={time.perf_counter() - t0:.3f} s"
            )
        else:
            self.message = (
                f"规划失败（耗时 {time.perf_counter() - t0:.3f} s）。"
                f"请检查起终点是否在浅色可通行区，或减小安全裕度后重建地图。"
            )

    def auto_goals(self):
        if self.costmap is None:
            return
        s, g = auto_pick_goals(self.costmap, use_inflated=False)
        self.start_xy = s
        self.goal_xy = g
        self.message = f"自动起终点: {s[0]:.1f},{s[1]:.1f} → {g[0]:.1f},{g[1]:.1f}"
        self.plan()

    # ---------- 绘制 ----------
    def draw(self):
        self.screen.fill(BG)
        pygame.draw.rect(self.screen, (18, 22, 30), self.map_rect, border_radius=6)
        if self.costmap is not None:
            self._draw_costmap()
            self._draw_path()
            self._draw_markers()
        self._draw_panel()
        pygame.display.flip()

    def _draw_costmap(self):
        cm = self.costmap
        # 三层配色：空闲浅灰 / 仅膨胀区中灰 / 致命占据深色
        if self._map_surface is None or self._map_surface_key != id(cm):
            occ = np.asarray(cm.occupancy)
            inf = np.asarray(cm.inflated)
            h, w = occ.shape
            max_dim = 700
            step = max(1, max(h, w) // max_dim)
            if step > 1:
                occ = occ[::step, ::step]
                inf = inf[::step, ::step]
            # 北在上
            occ = occ[::-1]
            inf = inf[::-1]
            h2, w2 = occ.shape
            rgb = np.zeros((h2, w2, 3), dtype=np.uint8)
            free = inf == 0
            inflated_only = (inf != 0) & (occ == 0)
            lethal = occ != 0
            rgb[free] = (210, 218, 228)   # 可通行
            rgb[inflated_only] = (90, 100, 120)  # 膨胀带
            rgb[lethal] = (30, 34, 42)    # 致命障碍
            surf = pygame.surfarray.make_surface(np.transpose(rgb, (1, 0, 2)))
            self._map_surface = surf
            self._map_surface_key = id(cm)

        target_w = max(1, int(cm.width * cm.resolution * self._view_scale))
        target_h = max(1, int(cm.height * cm.resolution * self._view_scale))
        scaled = pygame.transform.scale(self._map_surface, (target_w, target_h))
        ox, oy = self._view_offset
        self.screen.blit(scaled, (ox, oy))
        pygame.draw.rect(self.screen, (90, 100, 120), self.map_rect, 1, border_radius=6)

    def _draw_path(self):
        if not self.path:
            return
        pts = [self.world_to_screen(p[0], p[1]) for p in self.path]
        if len(pts) >= 2:
            pygame.draw.lines(self.screen, PATH_C, False, pts, 2)
        for p in pts:
            pygame.draw.circle(self.screen, PATH_C, p, 3)

    def _draw_markers(self):
        # 起终点
        if self.start_xy:
            p = self.world_to_screen(*self.start_xy)
            pygame.draw.circle(self.screen, START_C, p, 7)
            # 车体 footprint 预览
            yaw = 0.0
            if self.goal_xy:
                import math

                yaw = math.atan2(
                    self.goal_xy[1] - self.start_xy[1],
                    self.goal_xy[0] - self.start_xy[0],
                )
            corners = self.cfg.vehicle.footprint_corners(
                self.start_xy[0], self.start_xy[1], yaw
            )
            pts = [self.world_to_screen(c[0], c[1]) for c in corners]
            pygame.draw.polygon(self.screen, FOOT_C, pts, 1)
        if self.goal_xy:
            p = self.world_to_screen(*self.goal_xy)
            pygame.draw.circle(self.screen, GOAL_C, p, 7)

    def _draw_panel(self):
        pygame.draw.rect(
            self.screen, PANEL, (PANEL_X, 18, WIDTH - PANEL_X - 18, HEIGHT - 36), border_radius=8
        )
        x = PANEL_X + 16
        y = 32
        self.screen.blit(self.title.render("PCD 车辆导航", True, TEXT), (x, y))
        y += 36
        info_lines = [
            f"模式: {'设起点' if self.mode == 'start' else '设终点'}",
            f"分辨率 {self.cfg.resolution:.2f} m | 体素 {self.cfg.voxel_size:.2f} m",
            f"车 L={self.cfg.vehicle.length:.1f} W={self.cfg.vehicle.width:.1f} "
            f"R={self.cfg.vehicle.min_turn_radius:.1f}",
            f"安全裕度 {self.cfg.vehicle.safety_margin:.2f} m "
            f"| 膨胀 {self.cfg.vehicle.inflation_radius:.2f} m",
            "碰撞: footprint × occupancy",
            "点击侧栏按钮即可操作",
        ]
        for line in info_lines:
            self.screen.blit(self.font.render(line, True, TEXT), (x, y))
            y += 22
        # 按钮
        mouse = pygame.mouse.get_pos()
        for key, rect in self.buttons.items():
            selected = (key == "start" and self.mode == "start") or (
                key == "goal" and self.mode == "goal"
            )
            hover = rect.collidepoint(mouse)
            color = ACCENT if selected else ((55, 65, 82) if hover else (40, 48, 62))
            pygame.draw.rect(self.screen, color, rect, border_radius=6)
            pygame.draw.rect(self.screen, (120, 135, 160), rect, 1, border_radius=6)
            label = self.button_labels[key]
            text = self.font.render(label, True, TEXT)
            self.screen.blit(text, text.get_rect(center=rect.center))
        # 状态
        y = 390
        self.screen.blit(self.font.render("状态:", True, TEXT), (x, y))
        y += 24
        msg = self.message or ""
        while msg and y < HEIGHT - 80:
            chunk = msg[:30]
            self.screen.blit(self.small.render(chunk, True, ACCENT), (x, y))
            msg = msg[30:]
            y += 18
        if self.start_xy:
            y += 6
            self.screen.blit(
                self.small.render(
                    f"起点 ({self.start_xy[0]:.1f}, {self.start_xy[1]:.1f})", True, START_C
                ),
                (x, y),
            )
            y += 18
        if self.goal_xy:
            self.screen.blit(
                self.small.render(
                    f"终点 ({self.goal_xy[0]:.1f}, {self.goal_xy[1]:.1f})", True, GOAL_C
                ),
                (x, y),
            )

    # ---------- 主循环 ----------
    def run(self):
        self.message = "预处理点云…"
        self.draw()
        pygame.event.pump()
        pts = self.prepare_points()
        self.message = f"滤波点数 {len(pts)}，构建代价地图…"
        self.draw()
        pygame.event.pump()
        self.rebuild_costmap()

        running = True
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    # 兼容不同键盘布局：优先 unicode
                    ch = (event.unicode or "").lower()
                    if event.key in (pygame.K_ESCAPE,) or ch == "q":
                        running = False
                    elif ch == "1" or event.key == pygame.K_1:
                        self.mode = "start"
                        self.message = "当前：设起点"
                    elif ch == "2" or event.key == pygame.K_2:
                        self.mode = "goal"
                        self.message = "当前：设终点"
                    elif ch == "p" or event.key == pygame.K_p:
                        self.plan()
                    elif ch == "a" or event.key == pygame.K_a:
                        self.auto_goals()
                    elif ch == "c" or event.key == pygame.K_c:
                        self.path = []
                        self.message = "已清空路径"
                    elif ch == "f" or event.key == pygame.K_f:
                        self.rebuild_costmap()
                    elif ch in ("+", "=") or event.key in (
                        pygame.K_PLUS,
                        pygame.K_EQUALS,
                        pygame.K_KP_PLUS,
                    ):
                        self.cfg.vehicle.safety_margin = min(
                            1.5, self.cfg.vehicle.safety_margin + 0.05
                        )
                        self.rebuild_costmap()
                    elif ch in ("-", "_") or event.key in (
                        pygame.K_MINUS,
                        pygame.K_KP_MINUS,
                    ):
                        self.cfg.vehicle.safety_margin = max(
                            0.0, self.cfg.vehicle.safety_margin - 0.05
                        )
                        self.rebuild_costmap()
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    mx, my = event.pos
                    # 侧栏按钮优先
                    hit = None
                    for key, rect in self.buttons.items():
                        if rect.collidepoint(mx, my):
                            hit = key
                            break
                    if hit == "start":
                        self.mode = "start"
                        self.message = "当前：设起点"
                    elif hit == "goal":
                        self.mode = "goal"
                        self.message = "当前：设终点"
                    elif hit == "plan":
                        self.plan()
                    elif hit == "auto":
                        self.auto_goals()
                    elif hit == "clear":
                        self.path = []
                        self.message = "已清空路径"
                    elif hit == "rebuild":
                        self.rebuild_costmap()
                    elif hit == "margin_up":
                        self.cfg.vehicle.safety_margin = min(
                            1.5, self.cfg.vehicle.safety_margin + 0.05
                        )
                        self.rebuild_costmap()
                    elif hit == "margin_down":
                        self.cfg.vehicle.safety_margin = max(
                            0.0, self.cfg.vehicle.safety_margin - 0.05
                        )
                        self.rebuild_costmap()
                    elif hit == "quit":
                        running = False
                    elif hit is None and self.costmap is not None and self.map_rect.collidepoint(mx, my):
                        wx, wy = self.screen_to_world(mx, my)
                        row, col = self.costmap.world_to_cell(wx, wy)
                        snapped = self.costmap.nearest_free_cell(
                            row, col, 30, use_inflated=False
                        )
                        if snapped is None:
                            self.message = "该位置附近无空闲格，请换点"
                        else:
                            wx, wy = self.costmap.cell_to_world(*snapped)
                            if self.mode == "start":
                                self.start_xy = (wx, wy)
                                self.message = "已设置起点，请再点图或点「设终点」"
                                self.mode = "goal"
                            else:
                                self.goal_xy = (wx, wy)
                                self.message = "已设置终点，可点「规划路径」"
            self.draw()
            self.clock.tick(30)
        pygame.quit()


def build_parser():
    p = argparse.ArgumentParser(description="PCD 车辆导航交互 UI（独立）")
    p.add_argument("--pcd", default=None, help="PCD 完整路径")
    p.add_argument("--maps-dir", default=os.path.join("PCD", "maps"))
    p.add_argument("--map-name", default=None)
    p.add_argument("--resolution", type=float, default=0.2)
    p.add_argument("--voxel", type=float, default=0.2)
    p.add_argument("--z-min", type=float, default=0.6)
    p.add_argument("--z-max", type=float, default=2.0)
    p.add_argument("--min-points", type=int, default=2)
    p.add_argument("--length", type=float, default=2.0, help="车长 m")
    p.add_argument("--width", type=float, default=1.0, help="车宽 m")
    p.add_argument("--wheelbase", type=float, default=1.5, help="轴距 m")
    p.add_argument("--min-turn-radius", type=float, default=4.0, help="最小转弯半径 m")
    p.add_argument("--safety-margin", type=float, default=0.2, help="安全裕度 m")
    p.add_argument("--ground-z", type=float, default=0.25)
    return p


def resolve_pcd(args) -> str:
    if args.pcd:
        if not os.path.isfile(args.pcd):
            raise SystemExit(f"[错误] PCD 文件不存在：{args.pcd}")
        return args.pcd
    maps_dir = args.maps_dir
    if not os.path.isdir(maps_dir):
        raise SystemExit(f"[错误] 地图目录不存在：{maps_dir}")
    name = args.map_name
    if not name:
        cands = sorted(f for f in os.listdir(maps_dir) if f.lower().endswith(".pcd"))
        if not cands:
            raise SystemExit(f"[错误] 目录 {maps_dir} 下没有 .pcd")
        name = cands[0]
        print(f"[提示] 自动选用地图：{name}")
    path = os.path.join(maps_dir, name)
    if not os.path.isfile(path):
        raise SystemExit(f"[错误] PCD 文件不存在：{path}")
    return path


def main(argv=None):
    args = build_parser().parse_args(argv)
    pcd = resolve_pcd(args)
    vehicle = VehicleSpec(
        length=float(args.length),
        width=float(args.width),
        wheelbase=float(args.wheelbase),
        min_turn_radius=float(args.min_turn_radius),
        safety_margin=float(args.safety_margin),
    )
    cfg = PipelineConfig(
        resolution=float(args.resolution),
        voxel_size=float(args.voxel),
        z_min=float(args.z_min),
        z_max=float(args.z_max),
        ground_z=float(args.ground_z),
        min_points_per_cell=int(getattr(args, "min_points", 2)),
        vehicle=vehicle,
    )
    print(f"[信息] 打开交互 UI: {pcd}")
    try:
        ui = PcdNavUI(pcd, cfg)
        ui.run()
        return 0
    except Exception as exc:
        import traceback

        traceback.print_exc()
        print(f"[致命] UI 启动失败：{exc}", file=sys.stderr)
        # 避免窗口一闪而过：等待用户按回车
        try:
            input("按回车退出…")
        except EOFError:
            pass
        return 1


if __name__ == "__main__":
    sys.exit(main())
