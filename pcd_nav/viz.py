"""可视化：代价地图俯视图 PNG 导出 + Open3D 路径三维展示。

- save_costmap_png：matplotlib Agg 无头渲染，不依赖显示器；
- show_path_open3d：点云 + 路径折线 + 起终点球体；show=False 时直接跳过。
"""

from __future__ import annotations

import os
from typing import Optional, Sequence

import numpy as np

from pcd_nav.types import Path, PathPoint, path_to_array


def save_costmap_png(
    costmap,
    path: Optional[Sequence[PathPoint]],
    out_path: str,
    use_inflated: bool = True,
    title: str = "代价地图与路径",
) -> str:
    """保存代价地图俯视图（可选叠加路径）为 PNG。

    参数:
        costmap: Costmap2D。
        path: 路径点 [(x, y, yaw), ...]，可为空。
        out_path: 输出 PNG 路径（父目录自动创建）。
        use_inflated: True 时绘制膨胀层，否则绘制原始占据层。
        title: 图标题。

    返回:
        实际写出的文件路径。
    """
    # 强制无显示后端，避免无 GUI 环境报错
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # 尽量选用支持中文的字体，避免标题/图例缺字警告
    plt.rcParams["font.sans-serif"] = [
        "Microsoft YaHei",
        "SimHei",
        "Noto Sans CJK SC",
        "DejaVu Sans",
    ]
    plt.rcParams["axes.unicode_minus"] = False

    out_path = os.fspath(out_path)
    parent = os.path.dirname(os.path.abspath(out_path))
    if parent and not os.path.isdir(parent):
        os.makedirs(parent, exist_ok=True)

    # 分层区域配色（优先 region），否则退回三层
    region = getattr(costmap, "region", None)
    occ = np.asarray(costmap.occupancy, dtype=np.float64)
    if use_inflated:
        inf = np.asarray(costmap.inflated, dtype=np.float64)
    else:
        inf = occ.copy()
    h, w = costmap.shape
    ox, oy = float(costmap.origin[0]), float(costmap.origin[1])
    res = float(costmap.resolution)
    extent = [ox, ox + w * res, oy, oy + h * res]

    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    if region is not None:
        reg = np.asarray(region)
        rgb[reg == 0] = (230, 232, 236)      # 空闲
        rgb[reg == 1] = (255, 193, 94)       # 低障
        rgb[reg == 2] = (35, 38, 45)         # 车高致命
        rgb[reg == 3] = (170, 140, 200)      # 纯高空可穿越
        rgb[reg == 4] = (120, 128, 140)      # 膨胀
    else:
        free = inf == 0
        inflated_only = (inf != 0) & (occ == 0)
        lethal = occ != 0
        rgb[free] = (230, 232, 236)
        rgb[inflated_only] = (120, 128, 140)
        rgb[lethal] = (35, 38, 45)

    fig, ax = plt.subplots(figsize=(10, 8))
    ax.imshow(rgb, origin="lower", extent=extent, interpolation="nearest")

    arr = path_to_array(path if path is not None else [])
    if arr.shape[0] >= 1:
        ax.plot(arr[:, 0], arr[:, 1], color="red", linewidth=2.0, label="路径")
        ax.plot(arr[0, 0], arr[0, 1], marker="o", color="green", markersize=8, label="起点")
        ax.plot(arr[-1, 0], arr[-1, 1], marker="o", color="blue", markersize=8, label="终点")
        ax.legend(loc="upper right")

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_title(title)
    fig.savefig(out_path, dpi=120, bbox_inches="tight")
    plt.close(fig)
    return out_path


def show_path_open3d(
    points_xyz: Optional[np.ndarray],
    path: Optional[Sequence[PathPoint]],
    voxel_size: float = 0.1,
    show: bool = True,
    path_z: float = 0.5,
    window_name: str = "PCD 路径可视化",
) -> bool:
    """Open3D 展示点云与路径。

    参数:
        points_xyz: (N, 3) 点云，可为 None（仅画路径）。
        path: 路径 [(x, y, yaw), ...]。
        voxel_size: 展示前对点云再降采样，>0 时生效。
        show: False 时直接跳过（无显示环境）。
        path_z: 路径折线抬升高度，便于俯视点云时看见。
        window_name: 窗口标题。

    返回:
        是否真正弹出了可视化窗口。
    """
    if not show:
        return False

    try:
        import open3d as o3d
    except ImportError:
        # 无 open3d 时静默跳过，不影响主管线
        return False

    geometries = []

    if points_xyz is not None:
        pts = np.asarray(points_xyz, dtype=np.float64)
        if pts.size > 0:
            if pts.ndim == 1:
                pts = pts.reshape(1, -1)
            pts = pts[:, :3]
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(pts)
            if voxel_size is not None and voxel_size > 0:
                pcd = pcd.voxel_down_sample(float(voxel_size))
            pcd.paint_uniform_color([0.55, 0.55, 0.55])
            geometries.append(pcd)

    arr = path_to_array(path if path is not None else [])
    if arr.shape[0] >= 2:
        pts3 = np.column_stack(
            [arr[:, 0], arr[:, 1], np.full(arr.shape[0], float(path_z))]
        )
        lines = [[i, i + 1] for i in range(pts3.shape[0] - 1)]
        colors = [[1.0, 0.15, 0.15] for _ in lines]
        line_set = o3d.geometry.LineSet()
        line_set.points = o3d.utility.Vector3dVector(pts3)
        line_set.lines = o3d.utility.Vector2iVector(lines)
        line_set.colors = o3d.utility.Vector3dVector(colors)
        geometries.append(line_set)

        # 起终点球体
        for idx, color in ((0, [0.1, 0.85, 0.1]), (-1, [0.15, 0.35, 1.0])):
            sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.25)
            sphere.translate(pts3[idx])
            sphere.paint_uniform_color(color)
            sphere.compute_vertex_normals()
            geometries.append(sphere)

    if not geometries:
        return False

    try:
        o3d.visualization.draw_geometries(geometries, window_name=window_name)
        return True
    except Exception:
        # 无显示环境（远程/无头）时静默失败
        return False
