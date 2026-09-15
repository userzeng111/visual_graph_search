#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PCD 车辆导航独立 CLI 入口。

与原 2D 演示（runner.py / pygame）完全解耦，仅依赖 pcd_nav 包。

用法示例:
    python pcd_nav_runner.py --pcd PCD/maps/lio_garden_GlobalMap.pcd --no-show
    python pcd_nav_runner.py --maps-dir PCD/maps --map-name lio_park_GlobalMap.pcd \\
        --start 0,0 --goal 20,5 --save-png out/nav.png --no-show
    python pcd_nav_runner.py --pcd xxx.pcd --auto-goals --resolution 0.15 --no-show
"""

from __future__ import annotations

import argparse
import os
import sys
from typing import Optional, Tuple

# 保证以脚本方式运行时也能找到 pcd_nav 包
_ROOT = os.path.dirname(os.path.abspath(__file__))
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

XY = Tuple[float, float]

# 缺省地图目录（相对当前工作目录）
DEFAULT_MAPS_DIR = os.path.join("PCD", "maps")


def _parse_xy(text: str) -> XY:
    """解析 'x,y' 米制坐标。"""
    raw = text.replace(" ", "")
    parts = raw.split(",")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError(
            f"坐标格式应为 x,y（米），实际收到：{text!r}"
        )
    try:
        return float(parts[0]), float(parts[1])
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"坐标数值非法：{text!r}") from exc


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="pcd_nav_runner",
        description="PCD 点云 → 代价地图 → 车辆 Hybrid A* 导航演示（独立入口）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )

    src = parser.add_argument_group("点云来源（--pcd 优先于 --maps-dir+--map-name）")
    src.add_argument(
        "--pcd",
        type=str,
        default=None,
        help="PCD 文件完整路径",
    )
    src.add_argument(
        "--maps-dir",
        type=str,
        default=DEFAULT_MAPS_DIR,
        help="地图目录（缺省 PCD/maps）",
    )
    src.add_argument(
        "--map-name",
        type=str,
        default=None,
        help="maps 目录下的地图文件名；省略时自动选目录内第一个 .pcd",
    )

    goals = parser.add_argument_group("起终点")
    goals.add_argument(
        "--start",
        type=_parse_xy,
        default=None,
        metavar="X,Y",
        help="起点世界坐标（米），例如 1.5,2.0",
    )
    goals.add_argument(
        "--goal",
        type=_parse_xy,
        default=None,
        metavar="X,Y",
        help="终点世界坐标（米）",
    )
    goals.add_argument(
        "--via",
        action="append",
        default=None,
        metavar="X,Y",
        help="中间点（可多次指定），顺序为 起点→via…→终点",
    )
    goals.add_argument(
        "--auto-goals",
        action="store_true",
        help="忽略手给起终点，在最大空闲连通分量上自动选取",
    )

    grid = parser.add_argument_group("地图与滤波")
    grid.add_argument(
        "--resolution",
        type=float,
        default=0.20,
        help="代价地图分辨率（米/格）",
    )
    grid.add_argument(
        "--voxel",
        type=float,
        default=0.20,
        help="体素降采样边长（米）",
    )
    grid.add_argument(
        "--z-min",
        type=float,
        default=0.60,
        help="障碍物高度下限（米）",
    )
    grid.add_argument(
        "--z-max",
        type=float,
        default=2.00,
        help="障碍物高度上限（米）",
    )
    grid.add_argument(
        "--no-ransac",
        action="store_true",
        help="关闭体素局部地面，退回绝对高度带",
    )
    grid.add_argument(
        "--debug",
        action="store_true",
        help="调试模式：VTK 分步弹窗可视化点云/地面/代价图",
    )
    grid.add_argument(
        "--ground-voxel",
        type=float,
        default=2.0,
        help="地面体素 XY 边长（米）",
    )
    grid.add_argument(
        "--min-points",
        type=int,
        default=1,
        help="格内判定占据的最小点数",
    )

    veh = parser.add_argument_group("车辆参数")
    veh.add_argument("--length", type=float, default=2.0, help="车长（米）")
    veh.add_argument("--width", type=float, default=1.0, help="车宽（米）")
    veh.add_argument("--wheelbase", type=float, default=1.5, help="轴距（米）")
    veh.add_argument(
        "--min-turn-radius", type=float, default=4.0, help="最小转弯半径（米）"
    )
    veh.add_argument(
        "--safety-margin", type=float, default=0.2, help="安全裕度（米，计入膨胀）"
    )
    veh.add_argument(
        "--ground-z",
        type=float,
        default=0.15,
        help="地面高度阈值（米），低于此值的点剔除",
    )

    out = parser.add_argument_group("输出与可视化")
    out.add_argument(
        "--ui",
        action="store_true",
        help="打开交互式 pygame UI（点选起终点）",
    )
    out.add_argument(
        "--no-show",
        action="store_true",
        help="不弹出 Open3D 窗口（无头/远程环境必开）",
    )
    out.add_argument(
        "--save-png",
        type=str,
        default=None,
        metavar="PATH",
        help="将代价地图俯视图与路径保存为 PNG",
    )
    out.add_argument(
        "--no-smooth",
        action="store_true",
        help="关闭路径平滑",
    )
    return parser


def resolve_pcd_path(args: argparse.Namespace) -> Tuple[Optional[str], str]:
    """解析出 PCD 路径；失败返回 (None, 错误中文描述)。"""
    if args.pcd:
        path = os.fspath(args.pcd)
        if not os.path.isfile(path):
            return None, f"PCD 文件不存在：{path}"
        return path, ""

    maps_dir = args.maps_dir or DEFAULT_MAPS_DIR
    if not os.path.isdir(maps_dir):
        return None, f"地图目录不存在：{maps_dir}"

    name = args.map_name
    if not name:
        cands = sorted(
            f for f in os.listdir(maps_dir) if f.lower().endswith(".pcd")
        )
        if not cands:
            return None, f"目录 {maps_dir} 下没有 .pcd 文件"
        name = cands[0]
        print(f"[提示] 未指定 --map-name，自动选用：{name}")

    path = os.path.join(maps_dir, name)
    if not os.path.isfile(path):
        return None, f"PCD 文件不存在：{path}"
    return path, ""


def main(argv: Optional[list] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    pcd_path, err = resolve_pcd_path(args)
    if err:
        print(f"[错误] {err}", file=sys.stderr)
        return 2

    from pcd_nav.types import PipelineConfig, VehicleSpec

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
        min_points_per_cell=int(getattr(args, "min_points", 1)),
        use_ransac_ground=not getattr(args, "no_ransac", False),
        ground_voxel_xy=float(getattr(args, "ground_voxel", 2.0)),
        pipeline_mode="debug" if getattr(args, "debug", False) else "full",
        vehicle=vehicle,
    )

    if getattr(args, "ui", False):
        from pcd_nav_ui import PcdNavUI

        ui = PcdNavUI(pcd_path, cfg)
        ui.run()
        return 0

    from pcd_nav.pipeline import run_pipeline

    start_xy: Optional[XY] = args.start
    goal_xy: Optional[XY] = args.goal
    vias = []
    for item in getattr(args, "via", None) or []:
        vias.append(_parse_xy(item))

    if args.auto_goals:
        start_xy = None
        goal_xy = None
        print("[提示] 已启用 --auto-goals，将在最大空闲连通分量上自动选取起终点。")
    elif start_xy is None or goal_xy is None:
        print("[提示] 起点/终点未给全，自动启用空闲区自动选取补齐缺省坐标。")
    if vias:
        print(f"[信息] 中间点数量: {len(vias)}")

    print(f"[信息] PCD: {pcd_path}")
    print(
        f"[信息] 分辨率={cfg.resolution} m，体素={cfg.voxel_size} m，"
        f"相对高度带=[{cfg.z_min}, {cfg.z_max}] m，"
        f"RANSAC地面={'开' if cfg.use_ransac_ground else '关'}，规划器={cfg.planner}"
    )

    result = run_pipeline(
        pcd_path,
        start_xy,
        goal_xy,
        cfg,
        smooth=not args.no_smooth,
        show=not args.no_show,
        save_png=args.save_png,
        via_points=vias,
    )

    used_start = result.get("start_xy")
    used_goal = result.get("goal_xy")
    if used_start is not None:
        print(f"[信息] 起点: ({used_start[0]:.3f}, {used_start[1]:.3f})")
    if used_goal is not None:
        print(f"[信息] 终点: ({used_goal[0]:.3f}, {used_goal[1]:.3f})")
    if result.get("points_after_filter"):
        print(f"[信息] 滤波后点数: {result['points_after_filter']}")
    if result.get("costmap") is not None:
        print(f"[信息] 空闲比例: {result['free_ratio']:.3f}")

    if result.get("success"):
        npts = len(result.get("path") or [])
        print(
            f"[成功] 是否成功: 是 | 路径长度: {result['length_m']:.2f} m | "
            f"耗时: {result['elapsed_s']:.2f} s | 路径点数: {npts}"
        )
        if args.save_png:
            print(f"[信息] 俯视图已保存: {args.save_png}")
        return 0

    print(
        f"[失败] 是否成功: 否 | 原因: {result.get('message', '未知')} | "
        f"耗时: {result.get('elapsed_s', 0.0):.2f} s",
        file=sys.stderr,
    )
    return 1


if __name__ == "__main__":
    sys.exit(main())
