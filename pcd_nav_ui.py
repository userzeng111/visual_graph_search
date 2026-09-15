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

WIDTH, HEIGHT = 1180, 860
MAP_VIEW = 760
PANEL_X = MAP_VIEW + 24
BG = (12, 15, 22)
PANEL = (28, 32, 42)
TEXT = (230, 235, 245)
ACCENT = (80, 187, 235)
START_C = (93, 220, 128)
GOAL_C = (255, 98, 118)
PATH_C = (255, 207, 64)
FREE_C = (210, 218, 228)
OCC_C = (30, 34, 42)
FOOT_C = (255, 160, 80)
# 分层区域色（region 索引）
LEGEND_ITEMS = (
    ((210, 218, 228), "空闲地面", "rel≈0，可通行"),
    ((255, 193, 94), "低障", "0~0.3 m 软代价"),
    ((30, 34, 42), "致命障碍", "0.3~2.0 m 车体+头碰"),
    ((170, 140, 200), "纯高空", ">2 m 无近地柱可穿越"),
    ((90, 100, 120), "膨胀带", "致命邻域安全区"),
)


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
        self.via_points = []  # 多个中间点
        self.path = []
        self.mode = "start"  # start | goal | via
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
        self.costmap_ready = False  # 点「生成代价地图」后才 True
        self.raw_points = None
        self.ground_plane = None
        # 地图列表
        self.map_choices = self._discover_maps(pcd_path)
        self.map_index = 0
        for i, p in enumerate(self.map_choices):
            if os.path.abspath(p) == os.path.abspath(pcd_path):
                self.map_index = i
                break
        self.pcd_path = self.map_choices[self.map_index] if self.map_choices else pcd_path
        # 侧栏：信息在上，按钮分组，图例+状态在下
        bw, bh = 380, 36
        bx = PANEL_X + 14
        row = lambda i: 200 + i * 42
        half = (bw - 8) // 2
        third = (bw - 16) // 3
        self.buttons = {
            "map_prev": pygame.Rect(bx, row(0), third, bh),
            "map_next": pygame.Rect(bx + third + 8, row(0), third, bh),
            "show_cloud": pygame.Rect(bx + 2 * (third + 8), row(0), third, bh),
            "build_cm": pygame.Rect(bx, row(1), half, bh),
            "debug_steps": pygame.Rect(bx + half + 8, row(1), half, bh),
            "start": pygame.Rect(bx, row(2), third, bh),
            "via": pygame.Rect(bx + third + 8, row(2), third, bh),
            "goal": pygame.Rect(bx + 2 * (third + 8), row(2), third, bh),
            "plan": pygame.Rect(bx, row(3), half, bh),
            "auto": pygame.Rect(bx + half + 8, row(3), half, bh),
            "clear": pygame.Rect(bx, row(4), half, bh),
            "del_via": pygame.Rect(bx + half + 8, row(4), half, bh),
            "margin_down": pygame.Rect(bx, row(5), half, bh),
            "margin_up": pygame.Rect(bx + half + 8, row(5), half, bh),
            "zmin_field": pygame.Rect(bx, row(6), third, bh),
            "zmax_field": pygame.Rect(bx + third + 8, row(6), third, bh),
            "apply_h": pygame.Rect(bx + 2 * (third + 8), row(6), third, bh),
            "export": pygame.Rect(bx, row(7), third, bh),
            "shot": pygame.Rect(bx + third + 8, row(7), third, bh),
            "quit": pygame.Rect(bx + 2 * (third + 8), row(7), third, bh),
        }
        self.button_labels = {
            "map_prev": "上一张图",
            "map_next": "下一张图",
            "show_cloud": "Open3D点云",
            "build_cm": "生成代价地图",
            "debug_steps": "VTK调试步骤",
            "start": "设起点",
            "via": "加中间点",
            "goal": "设终点",
            "plan": "规划路径",
            "auto": "自动选点",
            "clear": "清空路径",
            "del_via": "删末中间点",
            "margin_down": "裕度-",
            "margin_up": "裕度+",
            "apply_h": "应用高度",
            "export": "导出全图",
            "shot": "截图",
            "quit": "退出",
        }
        # 高度输入框状态
        self.zmin_text = f"{self.cfg.z_min:.2f}"
        self.zmax_text = f"{self.cfg.z_max:.2f}"
        self.height_input = None  # 'zmin' | 'zmax' | None

    @staticmethod
    def _discover_maps(pcd_path: str):
        cands = []
        if pcd_path:
            cands.append(os.path.abspath(pcd_path))
        for d in (
            os.path.join(_ROOT, "PCD", "maps"),
            os.path.abspath(os.path.join(_ROOT, "..", "..", "PCD", "maps")),
            r"D:\WorkSpace\DevProject\LearnTools\visual_graph_search-master\PCD\maps",
        ):
            if not os.path.isdir(d):
                continue
            for name in sorted(os.listdir(d)):
                if name.lower().endswith(".pcd"):
                    p = os.path.abspath(os.path.join(d, name))
                    if p not in cands:
                        cands.append(p)
        return cands[:8]

    # ---------- 数据 ----------
    def show_open3d_cloud(self):
        """Open3D 独立线程展示原始点云（按绝对 z 着色）。"""
        pts = self.raw_points
        if pts is None:
            pts = load_pcd_points(self.pcd_path)
            if self.cfg.voxel_size and self.cfg.voxel_size > 0:
                # 展示用再降一层，避免卡
                pts = voxel_downsample(pts, max(self.cfg.voxel_size, 0.2))
            self.raw_points = pts
        pts = np.asarray(pts, dtype=np.float64)
        if pts.shape[0] > 300000:
            idx = np.random.default_rng(0).choice(pts.shape[0], size=300000, replace=False)
            show_pts = pts[idx]
        else:
            show_pts = pts

        def _worker():
            try:
                import open3d as o3d

                pcd = o3d.geometry.PointCloud()
                pcd.points = o3d.utility.Vector3dVector(show_pts)
                z = show_pts[:, 2]
                zmin, zmax = float(z.min()), float(z.max())
                t = (z - zmin) / max(zmax - zmin, 1e-6)
                colors = np.stack([t, 1.0 - np.abs(t - 0.5) * 2, 1.0 - t], axis=1)
                pcd.colors = o3d.utility.Vector3dVector(colors)
                o3d.visualization.draw_geometries(
                    [pcd],
                    window_name=f"Open3D 点云 {os.path.basename(self.pcd_path)}",
                    width=1100,
                    height=800,
                )
            except Exception as exc:
                self.message = f"Open3D 打开失败: {exc}"

        import threading

        threading.Thread(target=_worker, daemon=True).start()
        self.message = f"已打开 Open3D：{os.path.basename(self.pcd_path)}（按 q 关闭该窗口）"

    def switch_map(self, delta: int):
        if not self.map_choices:
            self.message = "未发现地图文件"
            return
        self.map_index = (self.map_index + int(delta)) % len(self.map_choices)
        self.pcd_path = self.map_choices[self.map_index]
        self.points = None
        self.voxel_points = None
        self.raw_points = None
        self.ground_plane = None
        self.filtered = None
        self.costmap = None
        self.costmap_ready = False
        self._map_surface = None
        self.path = []
        self.message = f"已切换地图，请点「生成代价地图」：{os.path.basename(self.pcd_path)}"

    def build_costmap_now(self):
        """点击后才做：载点→RANSAC 归零→分层代价地图。"""
        self.message = "正在生成代价地图…"
        self.draw()
        pygame.event.pump()
        try:
            self.prepare_points()
            if self.filtered is None or len(self.filtered) == 0:
                self.message = "过滤后无点，无法建图"
                return
            self.rebuild_costmap()
            self.costmap_ready = True
            self.mode = "start"
            self.message = (
                f"代价地图就绪：{os.path.basename(self.pcd_path)} | "
                + (self.message or "")
            )
        except Exception as exc:
            import traceback

            traceback.print_exc()
            self.message = f"生成代价地图失败: {exc}"

    def prepare_points(self):
        if self.points is None:
            self.points = load_pcd_points(self.pcd_path)
        pts = self.points
        if self.cfg.voxel_size and self.cfg.voxel_size > 0:
            pts = voxel_downsample(pts, self.cfg.voxel_size)
        self.voxel_points = pts
        self.raw_points = pts
        return self._filter_by_height(pts)

    def _filter_by_height(self, pts):
        if getattr(self.cfg, "use_ransac_ground", False):
            from pcd_nav.costmap import normalize_ground_to_zero
            from pcd_nav.pcd_loader import estimate_local_ground_plane

            # 体素切块 → 贴近 XY 的单一局部平面
            info = estimate_local_ground_plane(
                pts,
                voxel_xy=float(getattr(self.cfg, "ground_voxel_xy", 2.0)),
                low_percentile=float(getattr(self.cfg, "ground_low_percentile", 15.0)),
                inlier_threshold=float(getattr(self.cfg, "ground_inlier", 0.15)),
                min_normal_z=float(getattr(self.cfg, "ground_min_normal_z", 0.92)),
            )
            a, b, c = info["plane"]
            ratio = info["inlier_ratio"]
            self.ground_plane = (a, b, c, ratio)
            self.ground_info = info
            pts = normalize_ground_to_zero(pts, (a, b, c), local_ground=True)
            veh_h = float(self.cfg.vehicle.height)
            head = float(getattr(self.cfg.vehicle, "headroom_h", 0.5))
            pts = height_band_filter(pts, self.cfg.z_min, max(self.cfg.z_max, veh_h + head + 0.5))
            self.message = (
                f"局部平面 z={a:+.4f}x{b:+.4f}y{c:+.2f} 内点{ratio:.1%} "
                f"体素{info['meta'].get('voxel_xy',0):.1f}m | "
                f"车高{veh_h}m 叠在平面上 | 高度带[{self.cfg.z_min:.2f},{self.cfg.z_max:.2f}]"
            )
        else:
            if self.cfg.ground_z is not None:
                pts = remove_ground(pts, self.cfg.ground_z)
            pts = height_band_filter(pts, self.cfg.z_min, self.cfg.z_max)
        self.filtered = pts
        return pts

    def debug_ground_steps(self):
        """调试：VTK 分步看 原始→候选→平面→归零。"""
        try:
            from pcd_nav import debug_viz
            from pcd_nav.costmap import normalize_ground_to_zero
            from pcd_nav.pcd_loader import estimate_local_ground_plane
        except Exception as exc:
            self.message = f"调试模块不可用: {exc}"
            return
        base = getattr(self, "voxel_points", None)
        if base is None:
            self.prepare_points()
            base = getattr(self, "voxel_points", None)
        if base is None or len(base) == 0:
            self.message = "无点云，无法调试"
            return
        debug_viz.show_cloud(base, title=f"原始/体素点云 N={len(base)}")
        info = estimate_local_ground_plane(
            base,
            voxel_xy=float(getattr(self.cfg, "ground_voxel_xy", 2.0)),
            low_percentile=float(getattr(self.cfg, "ground_low_percentile", 15.0)),
            inlier_threshold=float(getattr(self.cfg, "ground_inlier", 0.15)),
            min_normal_z=float(getattr(self.cfg, "ground_min_normal_z", 0.92)),
        )
        a, b, c = info["plane"]
        cands = info["candidates"]
        mask = info["candidate_inlier_mask"]
        col = np.zeros((max(len(cands), 1), 3))
        if len(cands):
            col = np.zeros((len(cands), 3))
            m = np.asarray(mask, dtype=bool)
            col[m] = (0.2, 0.9, 0.3)
            col[~m] = (0.9, 0.3, 0.2)
            debug_viz.show_cloud(
                cands, colors=col, plane=(a, b, c),
                title=f"体素地面候选 内点{info['inlier_ratio']:.1%}",
            )
        zeroed = normalize_ground_to_zero(base, (a, b, c), local_ground=True)
        debug_viz.show_cloud(zeroed, title="地面归零后（车高从此平面叠加）")
        self.message = f"调试完成 平面 z={a:+.4f}x{b:+.4f}y{c:+.2f}"

    def refilter_height(self):
        """仅按新高度带重滤波并重建代价地图（不重读 PCD）。"""
        base = getattr(self, "voxel_points", None)
        if base is None:
            self.prepare_points()
        else:
            self._filter_by_height(base)
        if self.filtered is None or len(self.filtered) == 0:
            self.message = "高度带过滤后无点，请放宽区间"
            return
        self.rebuild_costmap()

    def export_full_costmap(self):
        try:
            from pcd_nav.viz import save_costmap_png

            dest = os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                "out_preview",
                "ui_costmap_full.png",
            )
            os.makedirs(os.path.dirname(dest), exist_ok=True)
            save_costmap_png(self.costmap, self.path, dest)
            self.message = f"完整代价地图已保存: {dest}"
        except Exception as exc:
            self.message = f"导出失败: {exc}"

    def rebuild_costmap(self):
        inflation = self.cfg.vehicle.inflation_radius if self.cfg.inflate else 0.0
        opening = int(getattr(self.cfg, "opening_radius_cells", 1))
        try:
            from pcd_nav.costmap import build_regional_costmap

            self.costmap = build_regional_costmap(
                self.filtered,
                resolution=float(self.cfg.resolution),
                min_points_per_cell=int(self.cfg.min_points_per_cell),
                inflation_radius=inflation,
                opening_radius_cells=opening,
                vehicle_height=float(self.cfg.vehicle.height),
                low_obstacle_h=float(getattr(self.cfg.vehicle, "low_obstacle_h", 0.30)),
                headroom_h=float(getattr(self.cfg.vehicle, "headroom_h", 0.50)),
            )
        except Exception:
            self.costmap = build_costmap(
                self.filtered,
                resolution=float(self.cfg.resolution),
                min_points_per_cell=int(self.cfg.min_points_per_cell),
                inflation_radius=inflation,
                opening_radius_cells=opening,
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
    def _apply_height_inputs(self):
        try:
            zmin = float(self.zmin_text or "0")
            zmax = float(self.zmax_text or "2")
        except ValueError:
            self.message = "高度输入非法，请输入数字"
            return
        if zmax <= zmin:
            self.message = "上限必须大于下限"
            return
        self.cfg.z_min = zmin
        self.cfg.z_max = zmax
        self.height_input = None
        self.refilter_height()
        self.message = f"高度带已更新 {zmin:.2f}~{zmax:.2f} m，" + (self.message or "")

    def plan(self):
        if self.costmap is None:
            return
        if self.start_xy is None or self.goal_xy is None:
            self.message = "请先设置起点与终点（或点「自动选点」）"
            return
        t0 = time.perf_counter()
        chain = [self.start_xy] + list(self.via_points) + [self.goal_xy]
        full = []
        for i in range(len(chain) - 1):
            seg = list(
                plan_grid_astar(self.costmap, chain[i], chain[i + 1], use_inflated=True)
                or []
            )
            if not seg and HybridAStarVehicle is not None:
                try:
                    seg = list(
                        self.planner.plan(
                            self.costmap,
                            chain[i],
                            chain[i + 1],
                            self.cfg.vehicle,
                            heading_bins=self.cfg.heading_bins,
                            step_size=self.cfg.step_size,
                            allow_reverse=self.cfg.allow_reverse,
                            goal_tol_xy=self.cfg.goal_tol_xy,
                            time_limit_s=float(getattr(self.cfg, "time_limit_s", 4.0)),
                        )
                        or []
                    )
                except TypeError:
                    seg = list(
                        self.planner.plan(
                            self.costmap, chain[i], chain[i + 1], self.cfg.vehicle
                        )
                        or []
                    )
            if not seg:
                self.message = f"第 {i+1}/{len(chain)-1} 段规划失败"
                self.path = []
                return
            if full:
                seg = seg[1:]
            full.extend(seg)
        path = full
        try:
            path = smooth_path(path, self.costmap, self.cfg.vehicle) or path
        except Exception:
            pass
        self.path = path
        self.path_free = True
        self.message = (
            f"规划成功：{len(chain)-1} 段，长度={path_length(path):.2f} m，"
            f"点数={len(path)}，耗时={time.perf_counter() - t0:.3f} s"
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
        if self._map_surface is None or self._map_surface_key != id(cm):
            region = getattr(cm, "region", None)
            occ = np.asarray(cm.occupancy)
            inf = np.asarray(cm.inflated)
            h, w = occ.shape
            max_dim = 700
            step = max(1, max(h, w) // max_dim)
            if region is not None:
                reg = np.asarray(region)
                if step > 1:
                    reg = reg[::step, ::step]
                reg = reg[::-1]
                h2, w2 = reg.shape
                rgb = np.zeros((h2, w2, 3), dtype=np.uint8)
                rgb[reg == 0] = (210, 218, 228)
                rgb[reg == 1] = (255, 193, 94)
                rgb[reg == 2] = (30, 34, 42)
                rgb[reg == 3] = (170, 140, 200)
                rgb[reg == 4] = (90, 100, 120)
            else:
                if step > 1:
                    occ = occ[::step, ::step]
                    inf = inf[::step, ::step]
                occ = occ[::-1]
                inf = inf[::-1]
                h2, w2 = occ.shape
                rgb = np.zeros((h2, w2, 3), dtype=np.uint8)
                free = inf == 0
                inflated_only = (inf != 0) & (occ == 0)
                lethal = occ != 0
                rgb[free] = (210, 218, 228)
                rgb[inflated_only] = (90, 100, 120)
                rgb[lethal] = (30, 34, 42)
            surf = pygame.surfarray.make_surface(np.transpose(rgb, (1, 0, 2)))
            self._map_surface = surf
            self._map_surface_key = id(cm)

        target_w = max(1, int(cm.width * cm.resolution * self._view_scale))
        target_h = max(1, int(cm.height * cm.resolution * self._view_scale))
        scaled = pygame.transform.scale(self._map_surface, (target_w, target_h))
        ox, oy = self._view_offset
        self.screen.blit(scaled, (ox, oy))
        pygame.draw.rect(self.screen, (90, 100, 120), self.map_rect, 1, border_radius=6)
        # 地图左下角浮动图例
        self._draw_map_legend()

    def _draw_map_legend(self):
        lx, ly = self.map_rect.x + 10, self.map_rect.bottom - 118
        pad = pygame.Surface((210, 112), pygame.SRCALPHA)
        pad.fill((12, 15, 22, 180))
        self.screen.blit(pad, (lx, ly))
        y = ly + 6
        self.screen.blit(self.small.render("图例（相对地面高度）", True, (230, 235, 245)), (lx + 8, y))
        y += 18
        for color, name, desc in LEGEND_ITEMS:
            pygame.draw.rect(self.screen, color, (lx + 8, y + 2, 12, 12))
            self.screen.blit(self.small.render(f"{name}", True, (230, 235, 245)), (lx + 26, y))
            y += 16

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
        for i, vp in enumerate(self.via_points):
            p = self.world_to_screen(*vp)
            pygame.draw.circle(self.screen, (255, 207, 64), p, 6)
            label = self.small.render(str(i + 1), True, (20, 20, 20))
            self.screen.blit(label, label.get_rect(center=p))

    def _draw_panel(self):
        pygame.draw.rect(
            self.screen, PANEL, (PANEL_X, 18, WIDTH - PANEL_X - 18, HEIGHT - 36), border_radius=8
        )
        x = PANEL_X + 14
        y = 30
        self.screen.blit(self.title.render("PCD 车辆导航", True, TEXT), (x, y))
        y += 34
        mode_txt = {"start": "设起点", "via": "加中间点", "goal": "设终点"}.get(self.mode, self.mode)
        map_name = os.path.basename(self.pcd_path) if self.pcd_path else "-"
        info_lines = [
            f"地图: {map_name} ({self.map_index+1}/{max(len(self.map_choices),1)})",
            f"代价图: {'已生成' if self.costmap_ready else '未生成，点下方按钮'}",
            f"模式: {mode_txt} | 中间点 {len(self.via_points)} 个",
            f"高度带 {self.cfg.z_min:.2f}~{self.cfg.z_max:.2f} m（相对地面）",
            f"车 {self.cfg.vehicle.length:.0f}×{self.cfg.vehicle.width:.0f}×"
            f"{self.cfg.vehicle.height:.1f} m | 膨胀 {self.cfg.vehicle.inflation_radius:.2f} m",
        ]
        gp = getattr(self, "ground_plane", None)
        if gp and len(gp) >= 4:
            a, b, c, ratio = gp
            info_lines.append(
                f"RANSAC平面 z={a:+.4f}x{b:+.4f}y{c:+.2f} 内点{ratio:.1%}"
            )
        for line in info_lines:
            self.screen.blit(self.font.render(line, True, TEXT), (x, y))
            y += 22
        y += 4
        self.screen.blit(self.font.render("操作", True, ACCENT), (x, y))
        y += 8

        # 按钮 / 输入框
        mouse = pygame.mouse.get_pos()
        for key, rect in self.buttons.items():
            if key in ("zmin_field", "zmax_field"):
                active = self.height_input == ("zmin" if key == "zmin_field" else "zmax")
                bg = (20, 40, 55) if active else (35, 42, 55)
                border = ACCENT if active else (120, 135, 160)
                pygame.draw.rect(self.screen, bg, rect, border_radius=6)
                pygame.draw.rect(self.screen, border, rect, 2 if active else 1, border_radius=6)
                prefix = "下限 " if key == "zmin_field" else "上限 "
                val = self.zmin_text if key == "zmin_field" else self.zmax_text
                cursor = "|" if active else ""
                text = self.font.render(f"{prefix}{val}{cursor}", True, TEXT)
                self.screen.blit(text, text.get_rect(center=rect.center))
                continue
            selected = (
                (key == "start" and self.mode == "start")
                or (key == "goal" and self.mode == "goal")
                or (key == "via" and self.mode == "via")
            )
            hover = rect.collidepoint(mouse)
            color = ACCENT if selected else ((55, 65, 82) if hover else (40, 48, 62))
            pygame.draw.rect(self.screen, color, rect, border_radius=6)
            pygame.draw.rect(self.screen, (120, 135, 160), rect, 1, border_radius=6)
            label = self.button_labels[key]
            text = self.font.render(label, True, TEXT)
            self.screen.blit(text, text.get_rect(center=rect.center))

        # 颜色图例（高度语义）
        y = self.buttons["quit"].bottom + 14
        self.screen.blit(self.font.render("颜色图例（相对地面高度）", True, ACCENT), (x, y))
        y += 26
        for color, name, desc in LEGEND_ITEMS:
            pygame.draw.rect(self.screen, color, (x, y, 16, 16), border_radius=3)
            pygame.draw.rect(self.screen, (120, 135, 160), (x, y, 16, 16), 1, border_radius=3)
            self.screen.blit(self.small.render(f"{name}  {desc}", True, TEXT), (x + 24, y - 1))
            y += 22

        # 状态
        y += 6
        self.screen.blit(self.font.render("状态", True, ACCENT), (x, y))
        y += 22
        msg = self.message or ""
        max_w = WIDTH - PANEL_X - 40
        while msg and y < HEIGHT - 36:
            # 简单按字数折行
            chunk = msg[:28]
            self.screen.blit(self.small.render(chunk, True, (255, 207, 64)), (x, y))
            msg = msg[28:]
            y += 18
        if self.start_xy:
            self.screen.blit(
                self.small.render(
                    f"起点 ({self.start_xy[0]:.1f}, {self.start_xy[1]:.1f})", True, START_C
                ),
                (x, y),
            )
            y += 16
        if self.goal_xy:
            self.screen.blit(
                self.small.render(
                    f"终点 ({self.goal_xy[0]:.1f}, {self.goal_xy[1]:.1f})", True, GOAL_C
                ),
                (x, y),
            )

    # ---------- 主循环 ----------
    def save_screen(self, name: str = "ui_frame.png") -> str:
        """把当前 pygame 画面直接写成 PNG（不依赖系统截屏）。"""
        out_dir = os.path.join(_ROOT, "out_preview")
        os.makedirs(out_dir, exist_ok=True)
        dest = os.path.join(out_dir, name)
        try:
            pygame.image.save(self.screen, dest)
            self.last_shot = dest
            return dest
        except Exception as exc:
            self.message = f"保存画面失败: {exc}"
            return ""

    def run(self):
        self.message = (
            f"已载入地图名：{os.path.basename(self.pcd_path)}。"
            f"点「Open3D点云」看三维，点「生成代价地图」再导航。"
        )
        self.draw()
        pygame.event.pump()
        # 启动时自动弹出 Open3D 点云
        try:
            self.show_open3d_cloud()
        except Exception:
            pass
        running = True
        shot_cooldown = 0
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    ch = (event.unicode or "").lower()
                    # 高度输入模式
                    if self.height_input:
                        if event.key == pygame.K_RETURN or event.key == pygame.K_KP_ENTER:
                            self._apply_height_inputs()
                        elif event.key == pygame.K_ESCAPE:
                            self.height_input = None
                            self.message = "已取消高度输入"
                        elif event.key == pygame.K_BACKSPACE:
                            if self.height_input == "zmin":
                                self.zmin_text = self.zmin_text[:-1]
                            else:
                                self.zmax_text = self.zmax_text[:-1]
                        elif ch.isdigit() or ch == ".":
                            if self.height_input == "zmin" and len(self.zmin_text) < 6:
                                self.zmin_text += ch
                            elif self.height_input == "zmax" and len(self.zmax_text) < 6:
                                self.zmax_text += ch
                        continue
                    if event.key in (pygame.K_ESCAPE,) or ch == "q":
                        running = False
                    elif ch == "1" or event.key == pygame.K_1:
                        self.mode = "start"
                        self.message = "当前：设起点"
                    elif ch == "2" or event.key == pygame.K_2:
                        self.mode = "goal"
                        self.message = "当前：设终点"
                    elif ch == "3" or event.key == pygame.K_3:
                        self.mode = "via"
                        self.message = f"当前：加中间点（已有 {len(self.via_points)} 个）"
                    elif ch == "s" or event.key == pygame.K_s:
                        dest = self.save_screen("ui_manual.png")
                        self.message = f"已保存画面: {dest}"
                    elif ch == "p" or event.key == pygame.K_p:
                        if self.costmap_ready:
                            self.plan()
                    elif ch == "a" or event.key == pygame.K_a:
                        if self.costmap_ready:
                            self.auto_goals()
                    elif ch == "c" or event.key == pygame.K_c:
                        self.path = []
                        self.message = "已清空路径"
                    elif ch == "f" or event.key == pygame.K_f:
                        self.rebuild_costmap()
                    elif event.key == pygame.K_F12:
                        dest = self.save_screen("ui_frame.png")
                        self.message = f"已截图: {dest}"
                    elif ch in ("+", "=") or event.key in (
                        pygame.K_PLUS,
                        pygame.K_EQUALS,
                        pygame.K_KP_PLUS,
                    ):
                        self.cfg.z_max = min(5.0, self.cfg.z_max + 0.10)
                        self.refilter_height()
                    elif ch in ("-", "_") or event.key in (
                        pygame.K_MINUS,
                        pygame.K_KP_MINUS,
                    ):
                        self.cfg.z_min = max(0.0, self.cfg.z_min - 0.05)
                        self.refilter_height()
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    mx, my = event.pos
                    # 侧栏按钮优先
                    hit = None
                    for key, rect in self.buttons.items():
                        if rect.collidepoint(mx, my):
                            hit = key
                            break
                    if hit == "map_prev":
                        self.switch_map(-1)
                    elif hit == "map_next":
                        self.switch_map(1)
                    elif hit == "show_cloud":
                        self.show_open3d_cloud()
                    elif hit == "build_cm":
                        self.build_costmap_now()
                    elif hit == "debug_steps":
                        self.debug_ground_steps()
                    elif hit == "start":
                        if not self.costmap_ready:
                            self.message = "请先点「生成代价地图」"
                        else:
                            self.mode = "start"
                            self.message = "当前：设起点"
                    elif hit == "via":
                        self.mode = "via"
                        self.message = f"当前：加中间点（已有 {len(self.via_points)} 个）"
                    elif hit == "goal":
                        self.mode = "goal"
                        self.message = "当前：设终点"
                    elif hit == "plan":
                        if not self.costmap_ready:
                            self.message = "请先点「生成代价地图」"
                        else:
                            self.plan()
                            self.draw()
                            self.save_screen("ui_after_plan.png")
                    elif hit == "auto":
                        if not self.costmap_ready:
                            self.message = "请先点「生成代价地图」"
                        else:
                            self.auto_goals()
                            self.draw()
                            self.save_screen("ui_after_auto.png")
                    elif hit == "clear":
                        self.path = []
                        self.message = "已清空路径"
                    elif hit == "del_via":
                        if self.via_points:
                            self.via_points.pop()
                            self.message = f"已删末中间点，剩余 {len(self.via_points)} 个"
                        else:
                            self.message = "没有中间点可删"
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
                    elif hit == "zmin_field":
                        self.height_input = "zmin"
                        self.message = "输入高度下限（米，相对地面），回车确认"
                    elif hit == "zmax_field":
                        self.height_input = "zmax"
                        self.message = "输入高度上限（米，相对地面），回车确认"
                    elif hit == "apply_h":
                        self._apply_height_inputs()
                    elif hit == "export":
                        self.export_full_costmap()
                    elif hit == "shot":
                        dest = self.save_screen("ui_frame.png")
                        self.message = f"已截图: {dest}"
                    elif hit == "quit":
                        running = False
                    elif hit is None and self.height_input and not self.map_rect.collidepoint(mx, my):
                        # 点了非输入区则取消输入
                        self.height_input = None
                    elif hit is None and self.costmap is not None and self.map_rect.collidepoint(mx, my):
                        wx, wy = self.screen_to_world(mx, my)
                        row, col = self.costmap.world_to_cell(wx, wy)
                        snapped = self.costmap.nearest_free_cell(
                            row, col, 30, use_inflated=True
                        )
                        if snapped is None:
                            self.message = "该位置附近无空闲格，请换点"
                        else:
                            wx, wy = self.costmap.cell_to_world(*snapped)
                            if self.mode == "start":
                                self.start_xy = (wx, wy)
                                self.message = "已设置起点"
                                self.mode = "via"
                            elif self.mode == "via":
                                self.via_points.append((wx, wy))
                                self.message = f"已加中间点 #{len(self.via_points)}，可继续加或设终点"
                            else:
                                self.goal_xy = (wx, wy)
                                self.message = "已设置终点，可点「规划路径」"
            self.draw()
            self.clock.tick(30)
            shot_cooldown += 1
            if shot_cooldown >= 90:  # 约 3 秒自动落盘一帧，便于远程识图
                shot_cooldown = 0
                self.save_screen("ui_live.png")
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
    p.add_argument("--no-ransac", action="store_true", help="关闭体素局部地面")
    p.add_argument("--debug-pipeline", action="store_true", help="建图时 VTK 分步可视化")
    p.add_argument("--ground-voxel", type=float, default=2.0, help="地面体素 XY 米")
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
        ground_z=float(getattr(args, "ground_z", 0.25)),
        min_points_per_cell=int(getattr(args, "min_points", 1)),
        use_ransac_ground=not getattr(args, "no_ransac", False),
        ground_voxel_xy=float(getattr(args, "ground_voxel", 2.0)),
        pipeline_mode="debug" if getattr(args, "debug_pipeline", False) else "full",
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
