# native_nav：离线点云与车辆导航核心

C++17/PCL/VTK 离线导航模块：读取已有 PCD，保留真实地面高程，支持自实现局部平面、grid_map 格内聚类和 CSF 布料分离，经共同代价图适配生成分层地图，再执行整车预检与 Hybrid A*／栅格参考规划。Electron 主窗口位于 [electron_app](../electron_app/)。

## 技术文档

| 文档 | 用途 |
| --- | --- |
| [主程序运行说明](docs/主程序运行说明.md) | 启动与重编、界面操作、CLI和独立服务、检查入口 |
| [算法与建图流程](docs/算法与建图流程.md) | 三后端原理、地面来源、图层、审核补全、碰撞与规划 |
| [参数与输出说明](docs/参数与输出说明.md) | 当前配置、CLI映射、地图复用边界、导出契约 |

`docs/` 只维护这三份长期说明。开发方案、阶段测试和验收记录位于 [worklog](../worklog/index.md)；固定第三方版本、许可证与适配范围见 [third_party/README.md](third_party/README.md)。

面向零基础读者的[native_nav独立技术原理](../docx/native_nav框架与核心算法技术原理.md)详细解释C++框架、三种地面算法、分层地图、整车规划、会话与导出，含Mermaid图和LaTeX公式。

## 构建与运行

日常使用从仓库根目录启动，普通启动复用已有 Release，缺少程序时自动构建：

```powershell
.\start_pcd_nav.cmd
# 修改C++后关闭主窗口，再重编
.\start_pcd_nav.cmd -Build
```

默认环境为 Visual Studio 2022 x64、CMake、PCL 1.12.1（随附VTK 9.1及Boost）和已安装的 Electron。启动器可通过 `PCDNAV_PCL_ROOT`、`PCDNAV_ELECTRON` 指定位置；配置方式见[运行说明](docs/主程序运行说明.md)。

直接构建完整应用：

```powershell
cmake -S native_nav -B native_nav/build -G "Visual Studio 17 2022" -A x64 -DPCDNAV_ENABLE_OPENMP=ON -DPCDNAV_CSF_ENABLE_OPENMP=ON
cmake --build native_nav/build --config Release -j 4
.\native_nav\run.ps1 -Check
```

产物为 `native_nav/build/bin/Release/pcdnav_cli.exe`。`run.ps1` 补充 PCL、VTK、Boost 的运行库目录；直接调用 exe 时须自行配置运行库路径。直接 CMake 构建使用 `-DPCL_ROOT="安装目录"` 覆盖依赖根目录；已存在的构建缓存同时检查 `PCL_DIR/VTK_DIR/BOOST_ROOT`。

```powershell
.\native_nav\run.ps1 --pcd "PCD/maps/lio_park_GlobalMap.pcd" --mode full --costmap-only --export-dir "native_nav/out/park"
```

`full` 不开独立 VTK 窗口，`debug` 逐阶段弹窗；主窗口采用内嵌离屏 VTK。默认只建图，指定起终点或 `--auto-goals` 才规划。参数含逗号时用引号包裹。

## 源码职责

| 位置／目标 | 职责 |
| --- | --- |
| [include/pcdnav/model](include/pcdnav/model/) | 点云、地面来源、代价图、车辆与路径等公共模型 |
| [src/algorithms](src/algorithms/)／`pcdnav_algorithms` | 前处理、局部地面、代价图、碰撞、搜索与航点规划 |
| [src/backends](src/backends/)、[src/io](src/io/)／`pcdnav_adapters` | grid_map/CSF适配、文件与协议、导出 |
| [src/controllers](src/controllers/)／`pcdnav_controllers` | 管线装配与持久导航会话，状态归调用或实例 |
| [src/views/vtk](src/views/vtk/)／`pcdnav_vtk_view` | 场景、相机、离屏帧，RAII管理窗口生命周期 |
| [apps/pcdnav_cli.cpp](apps/pcdnav_cli.cpp) | CLI输入输出、控制器及视图的应用装配 |

算法不依赖控制器和视图，视图不调用规划。兼容入口 [core.hpp](include/pcdnav/core.hpp) 与 `pcdnav_core` 仍保留；新调用按职责使用头文件与构建目标。Electron 的 `models/views/controllers` 负责页面状态、显示和操作；[独立服务](../electron_app/services/pcd_navigation_service.js)负责调用原生核心。

仅构建本地算法：

```powershell
cmake -S native_nav -B native_nav/build-algorithms -G "Visual Studio 17 2022" -A x64 -DPCDNAV_BUILD_APPLICATION=OFF
cmake --build native_nav/build-algorithms --config Release -j 4
# 在已配置PCL/Boost运行库PATH的终端执行
ctest --test-dir native_nav/build-algorithms -C Release --output-on-failure
```

该配置不构建 CLI、第三方后端和文件 IO。完整应用使用 `-DPCDNAV_ENABLE_VTK=OFF` 关闭项目视图；PCL文件IO仍可能带入自身VTK依赖。线程设置只影响实际并行阶段，CSF布料迭代仍串行，无OpenMP时退回串行。

## 使用边界

- 导航使用“构建代价地图”；“查看原生算法输出”只查看上游分类／高程，不提供车辆可通行语义。
- 地面高程、实体占据和高度分类独立保存；待定高度和未知支撑保守阻挡，类别显隐不改变规划。
- 低障优先避让，必要时按车体与独立净空证据检查条件通行；栅格参考回退不保证最小转弯半径。
- 已有局部地图和指定路线的验证，不代表全图地面语义、连续灰区或任意路线已经验收。直接CLI中文输出路径仍有待办。

未完成事项见[当前问题索引](../worklog/index.md)，历史过程及验证见[归档索引](../worklog/history.md)。
