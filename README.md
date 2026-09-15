# Visual Graph Search（可视化图搜索）

基于 PyGame 的图搜索算法可视化演示工具。支持 8 种全局路径规划算法、3 种局部避障规划器，以及动态障碍物和实时运动仿真。

界面为中文，窗口固定 1180×760。英文版见 [README_en.md](README_en.md)。

![](images/demo.gif)

## 项目文件结构

| 文件 | 说明 |
|---|---|
| `runner.py` | 主入口，含全部 UI 与仿真主循环 |
| `board.py` | 栅格地图，含动态障碍和四邻接轨迹展开 |
| `solver.py` | 通用图搜索框架，8 种算法 |
| `local_planner.py` | 离散 DWA 局部规划器 |
| `frenet_planner.py` | Frenet-Lattice 局部规划器 |
| `hybrid_astar.py` | 简化 Hybrid A\* 恢复规划器 |
| `ui_metrics.py` | 算法运行耗时统计 |
| `pcd_nav/` | PCD 点云 → 代价地图 → 车辆 Footprint Hybrid A\*（独立包） |
| `pcd_nav_runner.py` | 点云导航独立 CLI 入口（与 2D 演示解耦） |
| `pcd_nav_ui.py` | 点云导航交互 UI（点选起终点/调车辆参数） |
| `tests/` | 单元测试，覆盖原规划器与 pcd_nav |

### PCD 车辆导航（独立入口）

原 2D 栅格演示不受影响。点云地图走独立管线：

```bash
# 依赖：open3d numpy scipy matplotlib（见 requirements.txt）
python pcd_nav_runner.py --pcd PCD/maps/lio_park_GlobalMap.pcd --no-show
python pcd_nav_runner.py --maps-dir <主仓>/PCD/maps --map-name lio_garden_GlobalMap.pcd \
    --resolution 0.2 --voxel 0.2 --save-png out/nav.png --no-show

# 交互 UI（点选起终点、调安全裕度、看 footprint）
python pcd_nav_ui.py --maps-dir <主仓>/PCD/maps --map-name lio_park_GlobalMap.pcd --resolution 0.2 --voxel 0.2
# 或
python pcd_nav_runner.py --pcd <path.pcd> --ui --length 2.5 --width 1.2 --min-turn-radius 5 --safety-margin 0.3
```

流程：体素切块取地面候选 → 拟合**贴近 XY 的单一局部平面** → 车高相对该平面归零 → 分层区域代价图 → Hybrid/栅格规划 → 多中间点分段。

```bash
# 全流程（无弹窗）
python pcd_nav_runner.py --pcd <path.pcd> --no-show
# 调试：VTK 分步看 原始→体素地面候选→平面→归零→分层图
python pcd_nav_runner.py --pcd <path.pcd> --debug --no-show --save-png out/nav.png
# UI：Open3D 点云 →「生成代价地图」或「VTK调试步骤」
python pcd_nav_ui.py --maps-dir <主仓>/PCD/maps --map-name lio_park_GlobalMap.pcd
```

## 当前功能

- 8 种全局规划器可选；3 种局部规划器（DWA、Frenet-Lattice、Hybrid A\*）可切换。
- 地图尺寸预设：`25×25`、`50×50`、`75×75`、`100×100`。
- 两种地图生成模式：**有效随机**（20% 墙体密度，最多 60 次重试，保证起终点曼哈顿距离 ≥ max(12, 1.2×最大边长) 且静态可达）与**标准演示**（种子 `20260714`，可复现）。
- 动态障碍物数量可配置（`1–12`），沿全局路径横穿布置，仿真步内移动并遇墙反弹。
- 持久化执行轨迹（亮绿）独立于全局路径（黄）和局部预测轨迹（青），可对比规划与实际路线。
- 局部规划失败时自动切换 Hybrid A\* 恢复规划；恢复也失败则暂停仿真。
- 最新一次全局规划耗时显示在界面底部。

### 颜色图例（与实际 RGB 一致）

| 颜色 | RGB | 含义 |
|---|---|---|
| 深蓝 | `(12, 15, 22)` | 空格 |
| 灰 | `(71, 77, 91)` | 静态障碍 |
| 橙 | `(255, 119, 78)` | 动态障碍 |
| 绿 | `(93, 220, 128)` | 起点 |
| 红 | `(255, 98, 118)` | 终点 |
| 白 | `(245, 245, 245)` | 机器人 |
| 蓝 | `(56, 83, 116)` | 全局搜索遍历 |
| 黄 | `(255, 207, 64)` | 全局参考路径 |
| 紫 | `(118, 68, 130)` | 局部候选遍历 |
| 青 | `(89, 220, 255)` | 局部预测轨迹 |
| 亮绿 | `(91, 235, 176)` | 已执行轨迹 |

### 全局规划器

| 名称 | 标识 | 类型 | Wikipedia |
|---|---|---|---|
| 深度优先搜索 (DFS) | `DFS` | 无信息 | https://en.wikipedia.org/wiki/Depth-first_search |
| 广度优先搜索 (BFS) | `BFS` | 无信息 | https://en.wikipedia.org/wiki/Breadth-first_search |
| 贪婪最佳优先 | `GREEDY_BFS` | 启发式 | https://en.wikipedia.org/wiki/Best-first_search |
| A\* | `A_STAR` | 启发式 | https://en.wikipedia.org/wiki/A*_search_algorithm |
| 双向 BFS | `BIDIRECTIONAL_BFS` | 无信息 | https://en.wikipedia.org/wiki/Bidirectional_search |
| Dijkstra | `DIJKSTRA` | 最短路 | https://en.wikipedia.org/wiki/Dijkstra%27s_algorithm |
| IDA\* | `IDA_STAR` | 启发式 | https://en.wikipedia.org/wiki/Iterative_deepening_A* |
| JPS | `JPS` | 网格加速 | https://en.wikipedia.org/wiki/Jump_point_search |

> **JPS 实现说明**：原始 JPS 依赖八方向网格与对角剪枝，本项目为纯四方向移动模型，因此 JPS 在此退化为与四方向兼容的保守 A\* 实现，保证结果正确。若需完整 JPS 加速效果，需将动作模型扩展为八方向。

### 局部规划器

| 名称 | 原理 | 参数 |
|---|---|---|
| `DWA` | 采样四个正交方向，每方向预测 4 格；按接近目标（−8×距离）、前进步数（+2×步数）、障碍净距（+1.5×min(净距,6)）综合评分 | horizon=4, lookahead=8 |
| `Frenet-Lattice` | 以全局路径为参考线，在横向偏移 −3 至 +3 上采样平滑候选轨迹；综合终端误差、横向偏移量、平滑度与障碍净距选优 | horizon=8, offsets=±3 |
| `Hybrid A\*` | 八方向航向状态空间 A\* 搜索；DWA 或 Frenet-Lattice 失败时自动兜底，也可直接选用 | 欧氏距离启发 |

所有执行轨迹遵循四邻接约束。斜向候选会被展开为安全正交序列（优先"先竖后横"，阻塞则"先横后竖"），两种序列均不可行则拒绝该候选。

## 快速开始

### 环境要求

Python 3.7+，`pygame`。

### 安装

```bash
$ git clone https://github.com/nahueespinosa/visual_search.git
$ pip install -r requirements.txt
```

### 运行

```bash
$ python runner.py
```

### 运行测试

```bash
$ python -m unittest discover -s tests -v
# 14 项测试，覆盖解算器、局部规划器、Frenet、Hybrid A*、UI 统计与地图生成
```

## 界面操作指南

### 右侧面板（从上到下）

| 控件 | 功能 |
|---|---|
| 全局规划器按钮（8 个，2 列） | 选择全局算法，高亮当前选中 |
| 地图尺寸按钮（4 个） | 切换 25×25 / 50×50 / 75×75 / 100×100 |
| **有效随机** | 随机生成起终点远离、20% 墙密度的可达地图 |
| **标准演示** | 种子 20260714 的可复现演示地图 |
| **计算全局** | 对当前地图运行选中的全局算法 |
| **动态数量** | 点击后键盘输入 1–12（Backspace 删除，自动校验 ≤12） |
| 局部规划器按钮 | 循环切换 DWA → Frenet-Lattice → Hybrid A\* |
| **启动/暂停** | 开始或暂停仿真 |
| **清除显示** | 清空全局路径与搜索显示 |

### 鼠标操作

- 左键点击地图格子：切换静态障碍（增/删），会清空当前路径。
- 左键点击面板按钮：触发对应功能。

### 键盘操作

- 点击"动态数量"按钮后，输入数字（1–12），Backspace 退格。点击其他区域或留空自动设为 3。

### 仿真机制

- 仿真步间隔 **260ms**（约 3.8 FPS），每步：动态障碍移动 → 局部规划 → 机器人执行轨迹第一格。
- 动态障碍沿路径横穿方向移动，遇墙/边界反弹。
- 机器人到达终点自动停止；无安全轨迹时暂停并提示。

## 技术细节

内部数据以图表示，每个节点对应一个网格状态，目标是在起点与终点之间找到路径。

![](images/graph.png)

`solver.py` 提供抽象搜索框架：一个 `Solver` 类，通过不同 Frontier 类型产生不同搜索行为。

```python
# 算法决定使用的前沿类型
frontier = (
    StackFrontier()
    if algorithm == self.DFS
    else QueueFrontier()
    if algorithm == self.BFS
    else GreedyFrontier(lambda node: self.environment.cost_to_target(node.state))
    if algorithm == self.GREEDY_BFS
    else GreedyFrontier(
        lambda node: self.environment.cost_to_target(node.state) + node.cost_from_source
    )
)
```

| Frontier | 数据结构 | 扩展策略 | 对应算法 |
|---|---|---|---|
| `StackFrontier` | 栈 (LIFO) | 最深节点 | DFS |
| `QueueFrontier` | 队列 (FIFO) | 最浅节点 | BFS |
| `GreedyFrontier` | 优先队列 | 代价最小节点 | Greedy BFS、A\*、Dijkstra |

启发函数为曼哈顿距离：`h = |x₁−x₂| + |y₁−y₂|`。

## 致谢

本项目灵感来源于 [CS50 课程 "Introduction to Artificial Intelligence with Python"](https://cs50.harvard.edu/ai/2020/)。
