# Visual Graph Search（可视化图搜索）

本仓库包含两个互相独立、可单独运行的路径规划程序：

- **程序一：Python 二维寻路算法教学演示** —— 基于 PyGame 的图搜索算法可视化演示，用于算法教学。
- **程序二：SLAM 离线点云代价地图导航** —— Electron + C++/PCL/VTK，从离线点云构建分层代价地图并规划车辆路径。

两者共用“在地图上找路”的主题，但地图表示、程序入口与技术栈互相独立；文档同样按程序分开维护。

---

## 程序一：Python 二维寻路算法教学演示

基于 PyGame 的图搜索算法可视化演示工具。支持 8 种全局路径规划算法、3 种局部避障规划器，以及动态障碍物和实时运动仿真。界面为中文，窗口固定 1180×760。

```bash
pip install -r requirements.txt
python runner.py                            # 启动演示
python -m unittest discover -s tests -v     # 运行 15 项测试
```

原 PyGame 二维演示在本机系统字体枚举时存在启动异常，完整窗口与日志／多算法对比尚有待办；状态见[当前问题索引](worklog/index.md)。

| 文档 | 内容 |
| --- | --- |
| [二维寻路算法技术原理](docx/二维寻路算法技术原理.md) | 完整文档：算法原理、程序结构、界面操作与颜色图例 |
| [README_en.md](README_en.md) | 英文说明 |

---

## 程序二：SLAM 离线点云代价地图导航

`electron_app/` 提供 Electron 主窗口，`native_nav/` 提供 C++17/PCL/VTK 核心。读取已有 PCD，经前处理、地面分离、非地面去噪、分层代价图和整车预检后规划路径。支持自实现局部地面（默认）、grid_map 和 CSF，车辆与路径保留实际地面高程。

```powershell
# 在仓库根目录执行；也可双击 start_pcd_nav.cmd
.\start_pcd_nav.cmd
# 修改 C++ 后先关闭窗口，再重编并启动
.\start_pcd_nav.cmd -Build
```

普通启动复用已有 Release，缺少程序时自动构建；默认 PCL 位于 `D:/DevTools/PCL 1.12.1`，可用 `PCDNAV_PCL_ROOT`、`PCDNAV_ELECTRON` 指定依赖位置。当前为开发环境启动器，未生成独立发行包，未使用 Qt。

主窗口按“选择PCD → 顶部构建代价地图 → 导航选点 → 顶部开始路径规划”操作。Hybrid A\* 失败时可能返回标记为回退的栅格参考路径，它通过整车碰撞与净空检查，但不保证最小转弯半径，不能直接作为车辆控制轨迹。

| 文档 | 内容 |
| --- | --- |
| [native_nav 模块说明](native_nav/README.md) | 构建方式、源码职责和模块依赖 |
| [主程序运行说明](native_nav/docs/主程序运行说明.md) | 启动、操作、CLI 与独立服务、常用检查 |
| [算法与建图流程](native_nav/docs/算法与建图流程.md) | 三后端原理、地面证据、代价图、碰撞及规划 |
| [参数与输出说明](native_nav/docs/参数与输出说明.md) | 当前参数、CLI 对应、复用边界与导出字段 |
| [native_nav 技术原理](docx/native_nav框架与核心算法技术原理.md) | 面向零基础读者的 C++ 模块教学文档 |

连续灰区、算法专项验收、真实多弯路线和直接 CLI 中文输出路径仍有待办，见[当前问题索引](worklog/index.md)；开发过程及历史验证见[归档索引](worklog/history.md)。

---

## 仓库文件分布

| 位置 | 说明 |
| --- | --- |
| `runner.py`、`board.py`、`solver.py`、`local_planner.py`、`frenet_planner.py`、`hybrid_astar.py`、`ui_metrics.py`、`tests/` | 程序一：二维演示代码与单元测试 |
| `native_nav/` | 程序二：C++17/PCL/VTK 离线导航核心 |
| `electron_app/` | 程序二：Electron 界面与独立 Node 算法服务 |
| `PCD/maps` | 程序二：点云地图数据 |
| `docx/` | 两程序的技术教学文档 |
| `worklog/` | 任务计划、问题索引与历史归档 |

## 致谢

本项目灵感来源于 [CS50 课程 "Introduction to Artificial Intelligence with Python"](https://cs50.harvard.edu/ai/2020/)。
