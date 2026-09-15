---
feature: pcd-costmap-nav-v2
status: delivered
updated: 2026-07-16
branch: feat/pcd-costmap-nav
commits: 
---

# PCD 代价地图修复与多中间点导航

## Report

**What was built** — 真实 LIO 点云改为「RANSAC+局部柱地面归零 → 分层区域代价（车高1.5+头碰0.5 致命；纯高空可穿越）→ 半宽膨胀」；规划默认 Hybrid、失败回退栅格 A*，支持多中间点分段拼接；UI 先 Open3D 看点云，点「生成代价地图」再建图，可切换 park/garden，高度输入框与颜色-高度图例。

**Verification** — `unittest discover -s tests`：57 项 PASS；park/garden 管线冒烟成功；UI 无头截图与本机窗口确认。

**Journey log** — 1) 绝对高度带在起伏 LIO 上漏检/误检。2) 对角线膨胀堵窄道，改为半宽。3) 大图 Hybrid 卡 UI，分段时间预算+栅格回退。4) 先建图后看云不符合用户流程，改为 Open3D 优先、按钮触发建图。

## [S1] Problem

真实 LIO 全局点云（park/garden）地面不在 z≈0，且约 40% 点为树冠/屋顶。当前**绝对高度带**投影导致近地树干/墙大量漏检、悬空点误检，自动规划结果不可信。同时导航仅支持起点→终点，缺少**多个中间点**顺序下发。

## [S2] Design

### 代价地图（RANSAC 地面）

1. 体素降采样（默认 0.15 m，保证 costmap 格内点密度）。  
2. **RANSAC 地面平面** `z = ax+by+c`：迭代抽样拟合，内点阈值默认 0.20 m；可多轮剥离多层地面。  
3. 对每点计算 **相对高度** `rel_z = z - ground(x,y)`；仅 `rel_z ∈ [h_min, h_max]`（默认 0.25–1.8 m）为近地障碍点。  
4. 栅格化：`min_points_per_cell` 默认 1（配合更细 voxel）；开运算去噪。  
5. 膨胀：`max(L/2, W/2) + safety_margin`（默认约 0.7 m），释放窄通道。  
6. UI/pipeline 吸附与 auto 选点统一 **inflated 空闲**。

### 规划（默认 Hybrid A*，多中间点分段）

- 路径点列：`start → w1 → w2 → … → wn → goal`（n≥0）。  
- 相邻两点 **分段 Hybrid A\***（footprint×occupancy），失败则该段 **回退栅格 A\***（膨胀图）。  
- 分段路径拼接，段边界做简单航向衔接；再对整条路径做碰撞捷径平滑（可选）。  
- Hybrid A*：`goal_tol_xy` 读配置；`time_limit_s` 默认 6s/段；`max_expansions` 可配。  
- CLI：`--via x1,y1 --via x2,y2 ...`；UI：「加中间点」模式，点图追加，支持清空/删末点/整链规划。

### 错误行为

- RANSAC 内点过少 → 中文报错并退回局部 min_z 地面估计。  
- 任一分段失败 → 返回 `success=False` 与失败段索引。  
- 中间点落在 occupied/膨胀区 → 自动吸附，失败则报错。

## [S3] Out of Scope

- 不做完整 SLAM/动态障碍；不改原 2D `runner.py`；不做 ROS。

## Tasks

- [ ] T1: RANSAC 地面 + 相对高度占据（loader/costmap）— acceptance: park 对比图可见更多连续近地障碍、更少悬空误检；单测覆盖平面拟合 (covers: S2)
- [ ] T2: 膨胀改为半宽包络 + pipeline/UI 吸附统一 inflated — acceptance: 窄走廊用例可通过；UI 点选不再落入膨胀带 (covers: S2; depends: T1)
- [ ] T3: 多中间点分段规划（pipeline + grid/hybrid 组合）— acceptance: 合成三段路径成功拼接；失败段可诊断 (covers: S2; depends: T2)
- [ ] T4: CLI `--via` 与 UI 多点交互 — acceptance: CLI 多 via 输出总长；UI 可加/删中间点并规划 (covers: S2; depends: T3)
- [ ] T5: 测试与文档 — acceptance: 全量 unittest 通过；README/spec 更新 (covers: S2; depends: T4)
