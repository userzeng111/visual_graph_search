---
feature: pcd-costmap-nav
status: delivered
updated: 2026-07-16
branch: feat/pcd-costmap-nav
commits: 
---

# PCD 代价地图车辆导航

## Report

**What was built** — 新增与原 2D 栅格演示完全解耦的 `pcd_nav` 包：Open3D 读 binary PCD → 体素/高度带/开运算 → 2D 代价地图（车体对角线包络膨胀）→ 膨胀图栅格 A*（默认）或 footprint Hybrid A*（可选）→ 平滑 → CLI/pygame UI。原 `runner.py` 等 2D 文件零改动。

**Verification** — `unittest discover -s tests`：54 项全绿；`lio_park`/`lio_garden` `--no-show` 自动选点规划成功（约 40 m / 200 点）；UI 本机可点选与规划。

**Journey log** — 1) match_font 在部分 Windows 上崩溃，改为直接读 `C:\Windows\Fonts`。2) 膨胀只按车宽导致 footprint 必撞，改为对角线包络。3) 大地图 Hybrid A* 卡 UI，主路径改为栅格 A*。4) 默认高度带过宽把树冠投成障碍，收紧到 [0.6,2.0] 并 min_points=2。

## [S1] Problem

现有可视化寻路软件仅支持手动生成的 2D 栅格地图（`runner.py` + `board.py`）。用户持有两张 LIO 全局点云地图（`PCD/maps/lio_garden_GlobalMap.pcd`、`lio_park_GlobalMap.pcd`），需要把点云转成可用于路径规划的代价地图，并按**车辆**导航语义做全局规划与可视化；同时**不得改动**原有 2D 演示的交互与算法行为。

## [S2] Design

### 架构（解耦）

新增包 `pcd_nav/` 与独立入口 `pcd_nav_runner.py`。原 `runner.py`、`board.py`、`solver.py`、局部规划器**零改动**。测试与真实地图通过 `--maps-dir` 解耦路径（默认 `PCD/maps`，worktree 中可指向主仓）。

```text
PCD (Open3D)
  → 体素降采样 + 高度带过滤 + 可选地面剔除
  → 2D 占据/代价栅格（分辨率可配，默认 0.10 m）
  → 车辆 footprint 膨胀代价
  → Footprint Hybrid A*（x, y, heading）
  → 路径平滑（可选）
  → Open3D/ matplotlib 可视化 + CLI 演示
```

### 模块契约

| 模块 | 职责 | 关键接口 |
|---|---|---|
| `pcd_nav/pcd_loader.py` | 读 PCD、降采样、高度/地面过滤 | `load_pcd(path) -> o3d.geometry.PointCloud`；`filter_points(xyz, z_min, z_max)` |
| `pcd_nav/costmap.py` | 点云投影为 2D 代价地图与膨胀 | `build_costmap(xyz, resolution, ...)` → `Costmap2D`（origin, resolution, occupancy, inflated） |
| `pcd_nav/vehicle.py` | 车体几何与 footprint 碰撞 | `VehicleSpec`（长宽轴距、最小转弯半径）；`footprint_cells(cell, heading)` |
| `pcd_nav/hybrid_astar_vehicle.py` | 带航向 Hybrid A* | `plan(start_xy, goal_xy, costmap, vehicle) -> path[(x,y,yaw)]` |
| `pcd_nav/smooth.py` | 路径短切线/圆弧平滑 | `smooth_path(path, costmap, vehicle)` |
| `pcd_nav/pipeline.py` | 端到端编排 | `run_pipeline(pcd_path, start, goal, **cfg)` |
| `pcd_nav/viz.py` | 点云 + 路径 2D/3D 展示 | `show_costmap` / `show_path_3d`（无显示环境可静默导出） |
| `pcd_nav_runner.py` | CLI 入口 | `--pcd` / `--maps-dir` / `--start` / `--goal` / `--resolution` / `--no-show` |

### 车辆与代价约定

- 默认车体：长 2.0 m、宽 1.0 m、轴距 1.5 m、最小转弯半径 4.0 m、高 1.5 m。
- 高度带：默认 z ∈ [0.3, 2.5] m 视为障碍物（树干/墙体/车辆），地面 z 过低可剔除。
- 占据：格内有点数 ≥ `min_points`（默认 1）记为 lethal；膨胀用圆形核，半径 = 车宽/2 + 安全裕度（默认 0.2 m）。
- Hybrid A*：航向离散 16 向；运动原语前进/倒车 + 左转/直行/右转；碰撞检查用 footprint 与膨胀代价联合判定。
- 起终点：CLI 可给米制坐标；也可用 `--auto-goals` 在最大空闲连通分量上自动取较远两点（便于演示）。

### 错误行为

- PCD 不存在/空点云 → 非零退出并中文报错。
- 起终点落在 occupied/膨胀区 → 尝试在邻域内吸附到最近 free 格；失败则报错退出。
- 规划失败 → 返回空路径并在 CLI 输出诊断（膨胀率、空闲格比例）。

### 测试边界

- 合成点云（墙 + 走廊）即可测完整管线，不依赖 50MB 真实 PCD。
- 真实地图仅作可选集成冒烟（`--no-show`、小分辨率、超时保护）。
- 原有 `tests/` 14 项必须仍全部通过（证明 2D 未回归）。

## [S3] Out of Scope

- 不修改原 `runner.py` UI、不共享 pygame 主循环。
- 不做完整 SLAM / 位姿估计 / 动态障碍仿真。
- 不做 ROS/Nav2 导出，不做实时控制接口。
- 不在本次引入深度学习语义分割。

## Tasks

- [x] T1: 点云加载与预处理（`pcd_loader`）— acceptance: 能读 binary PCD，体素降采样与高度带过滤可单测，返回 Nx3 数组 (covers: S2)
- [x] T2: 代价地图构建与膨胀（`costmap`）— acceptance: 合成点云生成正确 origin/resolution/occupancy/inflated，膨胀半径可测 (covers: S2; depends: T1)
- [x] T3: 车辆 footprint 与 Hybrid A*（`vehicle` + `hybrid_astar_vehicle` + `grid_astar`）— acceptance: 走廊地图上可规划含航向路径，障碍旁不可穿越 footprint；膨胀图 A* 大图可解 (covers: S2; depends: T2)
- [x] T4: 平滑、编排、可视化与 CLI/UI — acceptance: `python pcd_nav_runner.py --pcd <file> --no-show` 可输出路径；`pcd_nav_ui.py` 可交互 (covers: S2; depends: T3)
- [x] T5: 单元测试与原 2D 回归 — acceptance: 新测试全绿，原 `tests/` 全绿 (covers: S2)
- [x] T6: 依赖与文档 — acceptance: `requirements.txt` 增加可选依赖说明；README 补充 PCD 导航用法 (covers: S2; depends: T4)
