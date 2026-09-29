# Electron MVC与算法解耦

## 范围

按现有功能重构Electron程序：将页面状态、展示、操作流程和原生算法调用分开。C++中的地面提取、代价地图、车辆预检和规划算法保持原有实现；本轮不制作安装包或迁移Qt。保留已验收的低障修复，并在本次提交中一并保存其实现与验证。

## 依赖方向

```mermaid
flowchart LR
  V[View：DOM、Canvas、交互输入] -->|操作事件| C[Controller：操作流程]
  C -->|状态迁移| M[Model：参数、点位、地图、结果]
  C -->|更新展示| V
  C -->|白名单接口| P[preload：IPC桥]
  P --> E[Electron主进程：窗口及IPC适配]
  E -->|数据与回调| S[Node服务：参数、会话、结果]
  S -->|命令行及会话协议| N[C++ CLI：建图、预检、规划、VTK]
```

Model和算法服务不得引用DOM或Electron窗口对象。View不得启动C++进程或直接调用规划；Controller通过已有preload白名单请求业务。主进程只处理桌面能力及IPC适配，算法服务通过普通数据和回调返回日志、结果、VTK帧。

## 模块职责

| 模块 | 职责 |
|---|---|
| `electron_app/models/app_model.js` | 每个应用实例的参数、点位、地图/结果状态及状态迁移 |
| `electron_app/views/app_view.js` | 表单和画布、状态展示、坐标转换、显示与交互输入 |
| `electron_app/controllers/app_controller.js` | 配置加载保存、建图/规划/预检流程、异步请求与视图更新 |
| `electron_app/renderer.js` | 创建模型、视图和控制器并连接已有preload接口 |
| `electron_app/main.js` | Electron窗口、文件对话框、受限IPC和生命周期 |
| `electron_app/services/pcd_navigation_service.js` | 独立Node服务，持有任务和原生会话、启动CLI、处理帧/导航协议 |
| `electron_app/services/pipeline_data.js` | 参数签名、导航与VTK参数校验、原生输出读取与完整性验证 |
| `native_nav/` | 现有C++算法与CLI，不依赖Electron或页面控件 |

服务接收普通参数和字符串会话标识，通过`onLog`、`onFrame`回调返回数据。Electron窗口和Node脚本可以调用同一服务；界面修改不需要改动算法实现。这里的独立指不依赖Electron或DOM，原生点云和VTK运行库仍是现有程序依赖。

## 独立服务调用

在项目根目录运行：

```powershell
node electron_app/check_service.js
```

该检查直接调用服务处理完整garden地图，使用0.2 m拟合/分类容差并执行自动规划；不启动Electron。可通过两个位置参数指定PCD和结果目录：

```powershell
node electron_app/check_service.js PCD/maps/lio_garden_GlobalMap.pcd native_nav/validation/mvc_20260928/service
```

本轮实跑生成1309×969地图及19点Hybrid曲率路线，`service_check.json`保存选项、结果、耗时和C++导出目录。此路线验证接口连通性，不代表任意两点均可达。

## 保留契约

- 参数与显示选项自动保存；地图路径、ROI、路径点和检查位置不保存。
- 自实现、CSF及已存在的grid_map入口，原生输出与定制代价地图行为保留。
- 建图与规划入口、手动多点、预检、地图复用和参数变化后失效保留。
- 低障优先避让及条件通行、硬障和净空约束继续以C++计算结果为准。
- 二维缩放平移、点位标记，内嵌VTK阶段、类别显隐、旋转平移缩放保留。
- 任务并发控制、旧会话/旧帧隔离、错误反馈和退出时配置保存保留。

## 验证结果

| 检查 | 结果与证据 |
|---|---|
| JavaScript语法和4组Node回归 | 全部通过；覆盖配置保存、地图状态、模型实例隔离、无DOM请求构造、服务依赖边界、VTK IPC及旧会话隔离；`node_checks.log` |
| 独立Node服务：完整garden地图 | 建图与自动Hybrid规划成功，无参考路径回退；`service/service_check.json` |
| 真实Electron：完整park地图 | 自实现、CSF及现存grid_map入口均通过建图、鼠标选点、整车预检与地图复用规划；`ui/ui_check.json` |
| 三后端VTK交互 | 阶段切换、类别显隐、旋转、平移与缩放通过；同上 |
| 关闭并重启 | 参数和显示选项恢复，地图、ROI和点位为空；同上 |
| 原生输出与返回定制地图 | 完整park的CSF/grid_map原生阶段与交互通过，返回定制ROI地图后规划入口和VTK恢复；`native_ui/ui_native_check.json` |
| C++源码保留 | 本轮开始时记录的9份核心源码SHA256全部一致；`native_source_check.json` |

真实窗口中的自实现路线8点、约10.9 m，CSF路线9点、约20.8 m，已有grid_map路线5点、约8.7 m，均为Hybrid曲率路径并复用已建地图。本轮关注功能迁移，不是后端精度或性能对比：窗口回归沿用脚本已有参数，独立服务用0.2 m拟合/分类容差；路线也分别使用已有测试点位。CSF终点使用预检给出的可放置候选，不能将原始点击位置和实际规划端点混为一谈。

识图核查了自实现/CSF规划、内嵌VTK、CSF原生分类、返回定制地图和配置重启画面。原生截图脚本已补齐VTK队列空闲与图像解码等待，避免把切换前一帧当成最终显示；复跑后地面/非地面勾选与红绿画面一致。26张截图及结果入口见本机[验证图集](../validation/mvc_20260928/index.html)。

复现基础回归：

```powershell
node electron_app/test_settings.js
node electron_app/test_mvc.js
node electron_app/test_map_state.js
node electron_app/test_vtk_ipc.js
node electron_app/check_service.js
```

真实窗口回归使用独立临时配置目录，不覆盖用户设置：

```powershell
$env:PCDNAV_UI_OUTPUT = "$PWD/native_nav/validation/mvc_20260928/ui"
$env:PCDNAV_UI_LOCAL_PATH_JSON = "$PWD/native_nav/validation/low_obstacle_20260928/park_manual/path.json"
$env:PCDNAV_UI_CSF_PATH_JSON = "$PWD/native_nav/validation/full_pipeline_20260922/park_csf/path.json"
$env:PCDNAV_UI_GRID_MAP_PATH_JSON = "$PWD/native_nav/validation/full_pipeline_20260922/park_grid_map/path.json"
node electron_app/check_backends_ui.js
$env:PCDNAV_UI_OUTPUT = "$PWD/native_nav/validation/mvc_20260928/native_ui"
node electron_app/check_native_ui.js
```

这些真实回归依赖本机PCD、已有路线JSON、Electron、Playwright与原生Release运行库；仅检出代码无法获得忽略的大型验证数据。日常启动仍用根目录`start_pcd_nav.cmd`，本轮界面重构无需重编译C++。

本轮本机验证目录：`native_nav/validation/mvc_20260928/`。算法源码按本轮开始时的9文件SHA256基线核对；上轮低障修复继续保留。已知导航可达性、点云分类质量和CLI中文导出路径问题仍按原待办跟踪，MVC拆分不作为这些问题已解决的证明。用户实测正常并认可本轮结束，2026-09-29明确授权归档提交；记录已归档，与已验收的低障重构共同保存完整版本。
