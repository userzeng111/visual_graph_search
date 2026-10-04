# Visual Graph Search（可视化图搜索）

基于 PyGame 的图搜索算法可视化演示工具。支持 8 种全局路径规划算法、3 种局部避障规划器，以及动态障碍物和实时运动仿真。

界面为中文，窗口固定 1180×760。英文版见 [README_en.md](README_en.md)。

当前维护的项目说明交付范围为中文 `README.md`、英文 `README_en.md` 和中文 `docs/寻路算法技术原理.md`；当前仓库不包含西班牙语 README。

## SLAM 离线点云地图主程序

点云功能已整合到主目录：`electron_app/` 为主窗口，`native_nav/` 为 C++/PCL/VTK 核心。原 PyGame 二维演示仍由 `runner.py` 启动。

Electron已按MVC拆分：`models/`管理状态和参数，`views/`负责表单、二维画布及VTK帧展示，`controllers/`协调用户操作；`renderer.js`仅装配入口。原生任务由`services/pcd_navigation_service.js`统一调用，不依赖Electron或DOM，C++算法保持独立。MVC与独立服务已通过自动回归和用户实测。可运行`node electron_app/check_service.js`直接验证无界面的建图与规划；结构、调用方式及回归见[Electron MVC与算法解耦](native_nav/docs/20260928-ElectronMVC与算法解耦.md)。

Electron日志换行/错误详情与完整阶段说明已修复；内嵌VTK点大小已按用户反馈改为统一的1–20 px整数点径，1就是1像素，默认1，自动保存。旧倍率配置首次回到1 px，其他参数保留。6组Node、7项C++、实际像素测量及真实界面验证通过，新Release已同步；重启并重新建图即可使用；本轮界面修复已通过用户验收并归档。见[像素点径验证](native_nav/docs/20261004-VTK统一像素点径修正与验证.md)与[日志和阶段说明验证](native_nav/docs/20261004-Electron日志与VTK显示修复验证.md)。

日常使用可双击根目录 `start_pcd_nav.cmd`，或执行下面命令。普通启动复用已有Release程序；没有可执行文件时自动构建。修改C++后先关闭主窗口，再使用 `-Build` 重新编译并启动。

```powershell
Set-Location 'D:\WorkSpace\DevProject\LearnTools\visual_graph_search-master'
.\start_pcd_nav.cmd                # 启动 Electron 与内嵌 VTK
.\start_pcd_nav.cmd -Build         # 重新构建 C++ Release 并启动
```

启动脚本兼容 Windows PowerShell 5.1 和 PowerShell 7；含中文的 `.ps1` 文件须保留 UTF-8 BOM 编码。

`start_pcd_nav.cmd` 调用 PowerShell 脚本；脚本通过 CMake 构建 `native_nav/` 中的 C++ 核心，再启动 Electron 主窗口。界面 HTML/CSS/JavaScript 由已安装的 Electron 直接加载，当前未接入 CMake 启动目标或发布打包流程。`file:///` 地址用于访问文件，启动请双击 `.cmd` 或在终端执行上述命令；当前界面使用 Electron，未使用 Qt。

对外交付还需收集 Electron 运行时、C++ Release 程序及其 DLL，并适配发布目录路径；当前启动脚本用于开发环境，尚未生成独立发行包。外部程序可通过原生 `pcdnav_cli` 命令行传参调用算法。

本机默认依赖 PCL `D:/DevTools/PCL 1.12.1`、Electron `D:/DevTools/electron/node_modules/electron/dist/electron.exe`；可用 `PCDNAV_PCL_ROOT`、`PCDNAV_ELECTRON` 指定安装位置。主程序会保留原有 Path/PATH 并补齐 PCL、VTK、Boost 和 OpenNI2 的运行库路径。真实地图置于 `PCD/maps`，程序中选择 PCD 文件运行。

**调用已验收的0.2 m配置：** 在顶部“代价地图算法”选择“自实现”或“CSF”，再打开左侧“建图流程”按下表填写各阶段参数；这些是界面参数，不是启动脚本参数。随后选择 `PCD/maps/lio_park_GlobalMap.pcd` 或 `lio_garden_GlobalMap.pcd`，点击“构建代价地图”，切回“导航选点”设置起终点并点击“开始路径规划”。

| 界面配置 | 本轮测试值 |
|---|---|
| 近地审核/局部拟合容差、近地分类容差 | 均为 **0.2 m**，分类容差不得大于拟合容差 |
| CSF后端参数 → 地面阈值 | **0.2 m**，仅CSF使用 |
| 地图分辨率 / 降采样体素 | 0.2 m / 0（关闭） |
| 自实现局部地面块 / CSF布料分辨率 | 6 m / 0.5 m |
| CSF布料刚度 / 迭代次数 / 坡面后处理 | 2 / 500 / 开启 |
| 去噪半径 / 最少邻居数 | 0.35 m / 3 |
| 地面支撑半径 / 内部小孔补全 | 0.35 m / 开启 |
| 障碍膨胀 / 地形超限检查 | 均关闭 |
| 车辆长、宽、高、顶部余量 | 2、1、1.5、0.5 m |
| 安全余量 / 最小转弯半径 | 0.2 m / 4 m |

参数和显示选项修改后自动保存，重启恢复；启动脚本不会替你切换到0.2 m配置，也不会覆盖保存设置。切换后端或改变建图参数后需重新构建。导航使用“构建代价地图”；“查看原生算法输出”用于算法原始结果查看。完整路径、依赖环境变量设置及操作步骤见[主程序运行说明](native_nav/docs/主程序运行说明.md)。

顶部“代价地图算法”常驻在构建按钮旁，可直接切换自实现、CSF、grid_map；无需展开参数或离开导航选点页。选择CSF或grid_map后也可使用“查看原生算法输出”。默认入口、三后端真实ROI建图及配置恢复已验证；[入口截图](native_nav/validation/backend_entry_20260929/00_ui_startup.png)。

默认6m局部块、0.2m栅格，不降采样、不膨胀；地面保留实际起伏，车辆高度叠加在局部地面上。低障、车体、高空层可共存；小型近地灰点按有限邻域证据归一或作为疑似残影剔除，原始坐标仍可复查。支持主窗口旋转、平移、缩放、阶段切换和类别显隐。连续灰区与车辆路径可执行性仍有后续验证任务。

“自动起终点规划”先按整车尺寸和顶部净空筛选候选，再在最大安全连通域内选择连续水平或垂直路段作为演示；不代表全图最远点互通。手动起终点和多中间点仍使用完整车辆规划器。

主窗口按“选择 PCD → 顶部构建代价地图 → 左侧导航选点 → 顶部开始路径规划”操作。两个主按钮固定可见；“建图流程”按前处理、地面提取、网格分类、审核补全四阶段折叠，共定义49项统一配置，显示阶段耗时、数量和审核结果。地面分离后默认仅对非地面点追加一次孤立点去噪；局部拟合和安全邻域查询可并行，CSF布料模拟保持串行。普通手动规划复用已建 C++ 地图，只回传路径结果，二维底图也复用；界面分别显示规划耗时和二维刷新耗时。PCD、ROI、建图参数或车高/顶部余量变化时重建，开启膨胀时车长、车宽和安全余量变化也需重建。自动演示和独立 `inspect` 检查仍走完整构建流程。界面性能基线见[规划显示性能与建图流程配置](native_nav/docs/20260929-规划显示性能与建图流程配置.md)；本轮去噪、线程及审核补全说明见[分离后去噪与审核阶段配置](native_nav/docs/20260930-分离后去噪与审核阶段配置.md)。

本机真实park同图同点三次复测：二维显示从11.68–12.10秒降至118–122毫秒，VTK新帧在292–309毫秒完成解码；默认地图10个掩码与9个高程/来源数组一致。C++与Node检查、真实park界面及garden独立服务回归通过；性能、流程配置及顶部算法入口已通过用户实际验收并归档。见[实施与验证报告](native_nav/docs/20260929-规划显示性能与建图流程配置.md)和[本机验证汇总与截图](native_nav/validation/pipeline_20260929/index.html)。

车辆、规划、建图参数及显示选项修改后自动保存，关闭前保存最后输入，重启恢复。配置位于 `%APPDATA%\pcd-nav-electron\pcd-nav\settings.json`；左侧底部显示保存状态并提供“恢复默认设置”。地图路径、ROI、起终点、中间点及检查位置不持久化；恢复默认时保留当前会话这些输入。损坏配置先备份再回退默认，保存失败会提示并保留原配置。配置回归可运行 `node electron_app/test_settings.js`、`node electron_app/test_map_state.js`、`node electron_app/test_vtk_ipc.js`。

未填写朝向的点已改为检查可行朝向；显式朝向及2m吸附上限保留。界面显示含余量的整车足迹、冲突格、候选位置和失败路段，改点即清除旧路线。真实 garden 五点均通过位姿预检，原车辆约束下的首段尚待新版规划器复测；短路段成功不能替代五点全程验证。

已修复转弯原语与航向离散不匹配造成的搜索漏解；车辆栅格参考搜索逐边检查整车足迹与净空，遇到冲突继续绕行。失败信息区分候选耗尽、扩展预算和超时，并给出首个受阻候选。park用户原始短段在相同地图及车辆约束下，主窗口复用建图结果生成27点、约11.18m的Hybrid曲率路径；历史截图已清理，可从Git历史恢复。端点预检成功仍不能作为任意路段可达证明。

当前仅完成阶段归档，用户仍反馈导航存在问题，尚未通过整体验收。新反馈复现与更广路线验证保留在 [后续待办](worklog/active/pcd_nav/20260921-13-导航剩余问题与后续验证.md)，garden五点首段继续待复测。

任务状态见[当前索引](worklog/index.md)与[历史归档](worklog/history.md)。活跃索引已按任务正文同步，区分尚未解决、待验收和已验收待归档事项；历史验证不代表当前版本已重新复测。当前重点仍为garden原五点路线、连续灰区与墙体高度分类，以及CLI中文导出路径；发布打包暂缓。

2026-10-04已整合归档地图手动点选、真实PCD建图启动修复、规划入口与布局、算法复核、规划文档同步、功能必要性审核及任务盘点共7项；未完成任务仍以当前索引为准。

原PyGame二维演示当前在本机系统字体枚举时可复现异常，完整窗口启动待修复；界面目前仅显示最近一次全局结果，历史日志与多算法对比尚未接入绘制。该状态属于Python二维演示，Electron点云主窗口的验收范围独立。

低障通行已改为普通路线优先，必要时才评估条件通行；车体障碍、未知/待定实体及顶部净空约束继续有效。主窗口和内嵌VTK分别说明端点是否需要低障通行、最终路线是否实际经过低障。原地图分类保留，规划策略封装为对象；C++、界面状态及真实地图回归通过，用户已认可，已与MVC重构共同归档。见[设计与验证](native_nav/docs/20260928-低障优先避让与条件通行.md)及本机[路线图](native_nav/validation/low_obstacle_20260928/index.html)。

三后端已接入主窗口：自实现（默认）、固定版本 grid_map、CSF，共用 C++ `CostmapAdapter`、车辆分类、预检与规划。两张真实地图×三后端建图/曲率规划、主窗口选点/地图复用/内嵌VTK及重启恢复已验证，原自实现地图与改造前逐格一致。参数和显示自动保存，切换后端需重建。见 [实施与验证](native_nav/docs/20260921-三后端实施与验证.md)；旧66张阶段图属于已清理的过程产物。本阶段已按用户要求归档；CSF地面容差较宽，减少低障不等于更准确，整图语义及原导航问题继续保留待验。

开源后端另提供原生输出入口：完整原始 PCD 按固定上游默认参数直接生成 grid_map 高程地图，或 CSF 地面/非地面分类及布料面。该入口跳过项目去噪、二次分类和补全，结果在主窗口内嵌 VTK 查看，不用于车辆规划。原始矩阵、索引和点云单独导出；CLI 使用 `--native-output --ground-backend grid_map` 或 `csf`，详见 [原生输出说明](native_nav/README.md#开源算法原生输出)。

原生输出已通过两张完整真实地图、原值对照及主窗口交互验证；最新park原生分阶段截图见[验证汇总](native_nav/validation/pipeline_20260929/index.html)。grid_map 官方默认参数下的稀疏高程原样保留，未为改善外观补点；CSF 原生地面分类不代表车辆可通行。原生输出实现阶段已按用户要求归档。

[原生输出质量评估](native_nav/docs/20260922-原生输出质量评估.md)已按公开分类/高程指标梳理并量化两图观测覆盖、连通性和内部残差：grid_map 默认输出稀疏，CSF 低障保留仍需独立标注验证。当前无独立真值，不宣称准确率或导航合格；评估及原生实现已按用户要求阶段归档。

两张真实地图按 CSF 原生索引拆分的地面/非地面 PCD 位于 `native_nav/validation/csf_classified_20260922/`，文件名后缀为 `_ground.pcd`、`_non_ground.pcd`，保留原始 XYZ 和 intensity；完整性、互斥性及坐标核查见同目录 `verification.json`。

面向初学者的 [grid_map 与 CSF 原理教程](native_nav/docs/20260922-grid_map与CSF核心算法原理.md) 包含生活类比、数学推导、Mermaid图及真实结果；配套 [全流程实跑与多算法对比](native_nav/docs/20260922-全流程运行与多算法对比.md) 区分原生输出、定制地图和车辆规划。2026-09-22 两图三后端自动演示6/6成功，同一组固定点位4/6成功，grid_map两组失败诊断如实保留，不代表全图导航已通过验收。运行图保存在 `native_nav/validation/full_pipeline_20260922/`，不跟随Git。

当前推进范围（2026-09-23）：仅关注自定义局部地面与CSF；两图现有固定路线测试4/4成功。grid_map暂缓优化，已有实现及历史结果保留。

0.06 m统一分类阈值测试：自动导航4/4通过，固定路线3组曲率成功，garden/CSF仅返回栅格参考路径。旧结果保留在[统一参数测试报告](native_nav/docs/20260923-自定义与CSF统一参数测试.md)。

最新0.2 m测试（2026-09-24）：两后端分类阈值改为0.2 m，为满足参数校验，共用拟合容差同步由0.12提高到0.2 m；地图分辨率仍为0.2 m，产品默认值未修改。自动导航及固定曲率路线均4/4成功，无参考回退；44张阶段图、10张对照图及4张路线图已完成，自动/固定/截图地图数组一致。橙灰散点减少不等于低障识别准确率提高；见[测试报告](native_nav/docs/20260924-自定义与CSF二十厘米阈值测试.md)与[前后对照图](native_nav/validation/unified_local_csf_20260924_020/comparison_figures.html)，用户已认可本轮测试并结束，记录已归档，随启动说明一并提交。

完整批次可用 `node native_nav/tests/check_full_pipeline.js native_nav/validation/full_pipeline_20260922` 复现；其中原生和定制阶段分别保存。主窗口已补充VTK会话切换时旧异步回调隔离，回归同时检查实际新帧与缩放，避免仅凭地图数据就绪误判画面正常。教程、实跑材料、0.06m基线及配套修复已于2026-09-28按用户要求阶段归档提交；未解决导航问题仍在待办中。

### 技术文档大纲

| 阅读顺序 | 内容 | 文档 |
|---|---|---|
| 1 | 启动、构建、配置保存与地图选点规划 | [主程序运行说明](native_nav/docs/主程序运行说明.md) |
| 2 | 地面提取原理、数学表达、原生输出与车辆代价的区别 | [grid_map与CSF核心原理](native_nav/docs/20260922-grid_map与CSF核心算法原理.md) |
| 3 | 真实地图全流程、同区域对照与固定路线失败诊断 | [全流程运行与多算法对比](native_nav/docs/20260922-全流程运行与多算法对比.md) |
| 4 | 自定义与CSF统一0.06m参数的基线测试 | [统一参数测试](native_nav/docs/20260923-自定义与CSF统一参数测试.md) |
| 5 | 分类/拟合0.2m参数、变化分析与复现命令 | [0.2m测试报告](native_nav/docs/20260924-自定义与CSF二十厘米阈值测试.md) |
| 6 | Electron MVC职责、独立算法服务调用与回归 | [MVC与算法解耦](native_nav/docs/20260928-ElectronMVC与算法解耦.md) |
| 7 | 显示耗时、四阶段界面与地图复用边界 | [规划显示性能与建图流程配置](native_nav/docs/20260929-规划显示性能与建图流程配置.md) |
| 8 | 分离后二次去噪、线程范围、49项配置与审核门槛 | [分离后去噪与审核阶段配置](native_nav/docs/20260930-分离后去噪与审核阶段配置.md) |

文档与验证脚本随Git保存；PCD、截图和大型导出数据保存在本机 `native_nav/validation/`，仅检出代码不会获得全部图片。旧阶段过程截图、日志和已被C++方案取代的Python/Open3D方案已清理，仍可从Git历史恢复；本机现有0.06m、0.2m结果保留。grid_map保留历史原理与对比结果，当前优化范围仍为自定义和CSF。

内部小孔补全已接入：仅处理被同一道路可靠地面完整包围、最多9格且跨度不超过1m的空未知区，先恢复真实近地点支撑，再有限推断剩余孔格，保留坡面高程及推断净空来源。外边缘缺测、大孔及实体接触区保留。garden 实测补全41格，实体层不变；主窗口可切换补全标记、点击查看来源。旧六阶段对照属于已清理的过程产物，结论保留在归档记录。

在“代价地图导航”页可用滚轮放大、Shift＋左键或中键平移，在左侧“在地图上点选”选择起点、终点及中间点；点位即时标记，支持删除末点/清空和适配全图。手动规划必须提供起终点；若规划器在 2m 内吸附到有效车辆位置，日志会列出候选点位和偏移，实际路线另以规划结果为准。

真实 park 地图的多点车辆规划验证可使用：起点 `110.85097733,263.4821655,0`、中间点 `114.55097733,263.4821655`、终点 `118.25097733,263.4821655,0`，点击顶部“开始路径规划”。默认车辆尺寸下返回约 7.35m 的 Hybrid A* 路径；它是局部路段验证，不代表全图任意两点均可达。

详见 [原生构建与功能说明](native_nav/README.md)。当前阶段截图入口见上方0.06m与0.2m测试报告；旧验收截图已清理。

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
| `native_nav/` | 当前离线 PCD 导航核心：C++17、PCL、VTK、局部地面与车辆规划 CLI |
| `electron_app/` | 点云导航MVC界面及独立Node算法服务：调用 `native_nav` CLI，显示代价图与分步点云 |
| `tests/` | 原 2D 演示的单元测试 |

### PCD 车辆导航（当前 C++ 离线入口）

原 2D 栅格演示不受影响。点云地图由 `native_nav` 处理；真实 PCD 位于主仓的 `PCD/maps`，从主项目根目录访问时路径为 `PCD/maps`。

流程保留每个局部地面块的地图坐标高程 `g(x,y)`：可选体素降采样（默认关闭）→ 前处理去噪 → XY 局部块独立拟合地面 → 分离地面与非地面 → 只对非地面集合二次去噪 → 代价网格分类 → 近地点归一与疑似残影审核 → 有证据的封闭小孔补全 → 车辆/路径使用实际 Z。每个 6m 粗 RANSAC 面由严格地面种子启动区域生长的细格局部面，可跟随连续的上坡和下坡，折坡以共享边界连续性判断。原地面支撑受真实点观测半径约束；后续小孔补全单独记录来源，不反复传播。车辆体积从 `g` 到 `g + H`，顶部净空检查到 `g + H + headroom`。

先按 [native_nav README](native_nav/README.md) 构建，再在 PowerShell 中运行。含逗号的值必须加引号，避免 PowerShell 将它拆成多个参数：

```powershell
# 从主项目根目录调用；真实 PCD 位于 PCD/maps

# full：全流程但不弹 VTK 窗口；默认只建图，指定起终点才规划
.\native_nav\run.ps1 --pcd "PCD\maps\lio_park_GlobalMap.pcd" --mode full --costmap-only
# 下行仅说明参数格式；起终点和车高必须按已确认的地图、ROI 与可通行区域填写
.\native_nav\run.ps1 --pcd "PCD\maps\lio_park_GlobalMap.pcd" --mode full `
  --start "<起点X>,<起点Y>,<起点朝向>" --goal "<终点X>,<终点Y>,<终点朝向>" `
  --vehicle "<车长>,<车宽>,<车高>,<顶部余量>" --planner hybrid

# 截图模式写出各阶段 PNG（含去噪对照），但不弹窗；ROI 可按确认的局部区域附加为 --roi "xmin,ymin,xmax,ymax"
.\native_nav\run.ps1 --pcd "PCD\maps\lio_park_GlobalMap.pcd" `
  --mode full --costmap-only --screenshots "native_nav\validation\real"

# debug：VTK 阶段窗口，关闭当前窗口后继续下一步
.\native_nav\run.ps1 --pcd "PCD\maps\lio_park_GlobalMap.pcd" --mode debug --costmap-only
```

处理阶段依次为：原始点云、体素降采样、前处理孤立点去噪、局部候选与平面块、地面分离、分离后非地面二次去噪、非地面相对高度、网格分类、近地点归一、疑似残影剔除、封闭小孔补全、三维代价地图与固定车高、代价地图俯视与离线路径。正式构建的16张截图、参数/ROI/VTK实机验证和路径结果见[本轮报告](native_nav/docs/20260930-分离后去噪与审核阶段配置.md)及[阶段图索引](native_nav/validation/post_noise_20260930/index.html)。分离后二次去噪开关切换后的嵌入式 VTK 会话重建已通过5项 Node 回归和真实 ROI 连续重建检查。

Electron UI 也使用这套 C++ CLI：选择 PCD 后可建图、输入或点选起终点/中间点、选择 Hybrid 或栅格参考路径，并在主窗口内操作 VTK 三维视图。阶段、类别显隐和旋转/平移/缩放复用已有结果，不另开窗口。默认地面拟合块6m、代价栅格0.2m，建图不计算膨胀；去噪对照和剔除点可单独查看，拟合容差与地面点分类容差分开配置。Electron 依赖已安装时，可在 `electron_app` 目录执行 `npm run start`。

Hybrid 是默认车辆规划器。若 Hybrid 无法找到满足曲率的路径，程序可返回经过车辆足迹碰撞检查的栅格参考路径；该结果会标明回退，**不保证最小转弯半径**，不能直接当作车辆控制轨迹。显式 `--planner grid` 也具有同一限制。

“自动规划演示”会在最大车辆安全连通域中选择最长的水平或垂直安全直线段，不使用全图最远两点；它用于验证默认车辆流程，跨区域导航请在主窗口点选起终点和中间点。

> 真实地图导航验证已通过：park 自动车辆路径约 10.85m、garden 约 15.4m，均为 Hybrid A* 非回退路径；park 手动三点路径约 7.35m。主窗口显示、VTK 交互和 PNG 导出通过。旧截图与导出已清理，历史验证结论保留；长距离绕障和多弯道路段仍需单独验证。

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
# 15 项测试，覆盖原 2D 解算器、局部规划器、Frenet、Hybrid A*、UI 统计与地图生成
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

实体占据与高度分类分开保存：`occupied.raw` 保留非地面实体投影，`layer_mask.raw` 的第7位表示已占据但高度待定，第5位表示未确定空间。两者在主窗口独立勾选；高空实体不自动等同致命，待定高度仍保守阻挡规划。

墙体分类参考附近连续道路的局部高程，障碍地面参考半径默认3米，可在主窗口调整；该范围仅用于高度分类，不扩展可行驶地面，不合并局部平面。

局部地面拟合失败时，依次用原低分位的1/3、1/6重试（默认30%→10%→5%）；保留原有效平面，恢复面仍须通过原质量门槛及邻接可靠地面的连续性检查。导出中的 `recovered_ground_patches` 记录恢复块数。

代价地图的邻块连续性优先核对已验证局部细面共享边界，避免粗平面拟合偏差排除真实连续地面。剩余混层待定区域仍在验证，不能视为已全部修复；见 native_nav/README.md。

已加入少量近地灰点归一：仅处理有可靠邻域地面的小待定分量，保留原始XYZ及低障/车体/高空层；两张真实地图验证见 native_nav/validation/sparse_ground_20260917。

剩余独立近地灰点已追加有界残影剔除，原始坐标在主窗口剔除点视图中以橙色复查，数据保存为 layer_removed_ghost.xyz；不会修改原始PCD或地面高度。

同一区域的各阶段对照截图：运行 node native_nav/tests/capture_roi_stages.js，仅聚焦反馈ROI，不裁剪完整地图重新拟合；输出 ghost_cleanup_20260920/park_roi_stages/ROI阶段截图索引.html。
