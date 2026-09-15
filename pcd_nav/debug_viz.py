"""VTK 调试可视化：分步弹窗看点云/地面平面处理结果。

仅调试模式使用；全流程模式不 import 本模块。
"""

from __future__ import annotations

import os
from typing import Optional, Sequence, Tuple

import numpy as np


def _to_polydata(points: np.ndarray, colors: Optional[np.ndarray] = None):
    import vtk
    from vtk.util import numpy_support

    pts = np.asarray(points, dtype=np.float64)
    if pts.size == 0:
        pts = np.zeros((1, 3), dtype=np.float64)
    if pts.ndim == 1:
        pts = pts.reshape(1, -1)
    pts = pts[:, :3]

    vtk_pts = vtk.vtkPoints()
    vtk_pts.SetData(numpy_support.numpy_to_vtk(np.ascontiguousarray(pts), deep=True))

    verts = vtk.vtkCellArray()
    n = pts.shape[0]
    # 每个点一个 vertex
    ids = np.arange(n, dtype=np.int64)
    id_arr = np.empty(n * 2, dtype=np.int64)
    id_arr[0::2] = 1
    id_arr[1::2] = ids
    verts.SetCells(n, numpy_support.numpy_to_vtkIdTypeArray(id_arr, deep=True))

    poly = vtk.vtkPolyData()
    poly.SetPoints(vtk_pts)
    poly.SetVerts(verts)

    if colors is not None:
        col = np.asarray(colors, dtype=np.float64)
        if col.shape[0] == pts.shape[0] and col.shape[1] >= 3:
            col = np.clip(col[:, :3], 0.0, 1.0)
            poly.GetPointData().SetScalars(
                numpy_support.numpy_to_vtk(
                    np.ascontiguousarray((col * 255).astype(np.uint8)), deep=True
                )
            )
    return poly


def _height_colors(points: np.ndarray, vmin=None, vmax=None) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float64)
    if pts.size == 0:
        return np.zeros((0, 3))
    z = pts[:, 2]
    if vmin is None:
        vmin = float(np.percentile(z, 2))
    if vmax is None:
        vmax = float(np.percentile(z, 98))
    t = (z - vmin) / max(vmax - vmin, 1e-6)
    t = np.clip(t, 0, 1)
    # 蓝→青→黄→红
    r = np.clip(1.5 * t - 0.2, 0, 1)
    g = np.clip(1.0 - np.abs(t - 0.5) * 2.0, 0, 1)
    b = np.clip(1.2 - 1.5 * t, 0, 1)
    return np.stack([r, g, b], axis=1)


def show_cloud(
    points: np.ndarray,
    colors: Optional[np.ndarray] = None,
    title: str = "点云",
    plane: Optional[Tuple[float, float, float]] = None,
    plane_size: float = 20.0,
    block: bool = True,
    max_points: int = 400000,
    save_path: Optional[str] = None,
):
    """VTK 弹窗显示点云；可选叠加 z=ax+by+c 平面网格。"""
    try:
        import vtk
    except ImportError:
        print(f"[VTK不可用] {title} 点数={0 if points is None else len(points)}")
        return False

    pts = np.asarray(points, dtype=np.float64) if points is not None else np.zeros((0, 3))
    if pts.ndim == 1:
        pts = pts.reshape(1, -1)
    if pts.shape[0] > int(max_points):
        idx = np.random.default_rng(0).choice(pts.shape[0], size=int(max_points), replace=False)
        pts = pts[idx]

    if colors is None:
        colors = _height_colors(pts)
    poly = _to_polydata(pts, colors)

    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputData(poly)
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetPointSize(2)

    ren = vtk.vtkRenderer()
    ren.AddActor(actor)
    ren.SetBackground(0.08, 0.09, 0.12)

    if plane is not None:
        a, b, c = plane
        # 在点云 XY 范围铺一张平面
        if pts.shape[0]:
            x0, x1 = float(pts[:, 0].min()), float(pts[:, 0].max())
            y0, y1 = float(pts[:, 1].min()), float(pts[:, 1].max())
        else:
            x0, y0, x1, y1 = -plane_size, -plane_size, plane_size, plane_size
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        half = max(plane_size, 0.25 * max(x1 - x0, y1 - y0))
        # 用平面方程生成网格
        n = 20
        xs = np.linspace(cx - half, cx + half, n)
        ys = np.linspace(cy - half, cy + half, n)
        gx, gy = np.meshgrid(xs, ys, indexing="xy")
        gz = a * gx + b * gy + c
        grid = np.stack([gx.ravel(), gy.ravel(), gz.ravel()], axis=1)
        gpts = vtk.vtkPoints()
        from vtk.util import numpy_support

        gpts.SetData(numpy_support.numpy_to_vtk(np.ascontiguousarray(grid), deep=True))
        quads = vtk.vtkCellArray()
        for i in range(n - 1):
            for j in range(n - 1):
                p0 = i * n + j
                p1 = p0 + 1
                p2 = p0 + n + 1
                p3 = p0 + n
                quads.InsertNextCell(4)
                quads.InsertCellPoint(p0)
                quads.InsertCellPoint(p1)
                quads.InsertCellPoint(p2)
                quads.InsertCellPoint(p3)
        gpoly = vtk.vtkPolyData()
        gpoly.SetPoints(gpts)
        gpoly.SetPolys(quads)
        gm = vtk.vtkPolyDataMapper()
        gm.SetInputData(gpoly)
        ga = vtk.vtkActor()
        ga.SetMapper(gm)
        ga.GetProperty().SetColor(0.2, 0.9, 0.3)
        ga.GetProperty().SetOpacity(0.35)
        ren.AddActor(ga)

    ren.ResetCamera()
    win = vtk.vtkRenderWindow()
    win.SetWindowName(title)
    win.AddRenderer(ren)
    win.SetSize(1100, 800)

    if save_path:
        win.Render()
        w2i = vtk.vtkWindowToImageFilter()
        w2i.SetInput(win)
        w2i.Update()
        writer = vtk.vtkPNGWriter()
        writer.SetFileName(save_path)
        writer.SetInputConnection(w2i.GetOutputPort())
        writer.Write()

    if not block:
        win.Render()
        return True

    iren = vtk.vtkRenderWindowInteractor()
    iren.SetRenderWindow(win)
    iren.Initialize()
    win.Render()
    print(f"[VTK] {title} — 关闭窗口继续下一步…")
    iren.Start()
    return True


def color_by_label(labels: np.ndarray, n_classes: int = 5) -> np.ndarray:
    """0..n-1 标签 → RGB。"""
    palette = np.array(
        [
            [0.82, 0.85, 0.90],  # 0 灰
            [1.00, 0.76, 0.37],  # 1 橙
            [0.14, 0.15, 0.18],  # 2 黑
            [0.67, 0.55, 0.78],  # 3 紫
            [0.40, 0.45, 0.55],  # 4 蓝灰
            [0.20, 0.90, 0.35],  # 5 绿
        ],
        dtype=np.float64,
    )
    lab = np.asarray(labels).astype(np.int64)
    lab = np.clip(lab, 0, len(palette) - 1)
    return palette[lab]
