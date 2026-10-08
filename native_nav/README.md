# native_nav：离线 PCD 局部地面与车辆导航

`native_nav` 是当前的 C++17/PCL/VTK 离线点云导航入口。从已有 PCD 读取地图，保留当前位置的实际地面高程。支持自实现局部平面（默认）、grid_map 格内聚类高程、CSF 布料地面分离，通过同一个 C++ `CostmapAdapter` 构建车辆代价地图。两张真实地图的三后端与主窗口操作验证已通过；结果和限制见 [实施验证](docs/20260921-三后端实施与验证.md)。

面向零基础读者的[native_nav独立技术原理](../docx/native_nav框架与核心算法技术原理.md)详细解释C++框架、三种地面算法、分层地图、整车规划、会话与导出，含Mermaid图和LaTeX公式。

## 构建与运行环境

默认使用 PCL 1.12.1 及随附的 VTK 9.1、Boost。可通过环境变量 `PCDNAV_PCL_ROOT` 覆盖默认 PCL 根目录 `D:\DevTools\PCL 1.12.1`。

从仓库根目录构建：

```powershell
cmake -S native_nav -B native_nav/build -G "Visual Studio 17 2022" -A x64 -DPCDNAV_ENABLE_OPENMP=ON -DPCDNAV_CSF_ENABLE_OPENMP=ON
cmake --build native_nav/build --config Release -j 8
```

产物为 `native_nav/build/bin/Release/pcdnav_cli.exe`。`run.ps1` 会自动把 PCL、VTK 和 Boost 的运行时目录加入 `PATH`：

```powershell
# 从当前工作树根目录运行
.\native_nav\run.ps1 -Check
```

`-Check` 运行 CTest 中的合成场景与 CLI 回归检查。它们只验证程序行为，不能证明真实 SLAM 地图正确。

真实 garden 持久地图会话验证（预检、失败诊断、同图重复规划及地图文件不变）：

```powershell
node native_nav/tests/check_session.js PCD/maps/lio_garden_GlobalMap.pcd native_nav/validation/session_check
```

主窗口普通手动点位通过嵌入式 C++ 会话预检和规划，修改车高/顶部余量或建图参数才重建；开启膨胀时车长、车宽和安全余量变化也需重建。复用规划只返回路径与预检结果，界面保留地图和二维底图。未指定朝向允许离散方向检查，显式朝向不变；候选位姿可放置不代表整段可达。`path.json` 保存路径和逐点检查，`ceiling_known.raw` 区分未知、开放和有限顶部；原始地图导出在同会话规划中不重写。

各定制后端经`preparePointCloud`共用ROI、体素和前处理去噪，后续使用共同`CostmapAdapter`；没有跨构建中间点云缓存。主窗口按前处理、地面提取、网格分类、审核补全四阶段及独立性能设置显示52项共享配置（含后端专用字段）；参数及显示选项自动保存。地面分离后默认只对非地面点再做孤立点去噪，VTK可逐阶段对照分离前、保留和剔除点。地面审核与补全再分成近地归一、疑似残影剔除、封闭小孔补全三组，各组开关和阈值独立显示、校验及导出统计。局部块拟合、邻域查询和独立代价格分类支持OpenMP；CSF点转换和逐点分类可并行，布料迭代保持串行，无OpenMP时退回串行。性能设置可保存建图线程、单次搜索时间和Hybrid扩展预算；线程/预算变更不使地图过期，预算变更清除旧路，后续规划使用新值。原生算法输出仍绕过项目定制流程。参数范围、CLI 调用和实测限制见[分离后去噪与审核阶段配置](docs/20260930-分离后去噪与审核阶段配置.md)。

本轮缓冲导出、分类复用与统一性能配置已通过双构建各11项CTest、六组Node、全图产物对照及真实界面验证，日常Release已同步；线程日志按后端限定CSF说明，2026-10-05用户验收后共同归档。8线程本机完整garden/park的自实现与CSF耗时中位数降低约30%–49%；完整数据、生效方式与测量限制见[建图导航性能设置与验证](docs/20261005-建图导航性能设置与验证.md)。

后续审查的碰撞扫掠、VTK帧确认和非法预算输入三项缺陷已修复并同步日常Release，2026-10-08用户授权归档收口。扫掠保留原评分，增加区间包络、净空认证及实际低障触及标志；新版VTK按命令编号确认，超时仍保留地图，旧协议超时则作废会话。双构建各11项CTest、六组Node、六组真实ROI产物对照及真实VTK/地图复用验证通过；原garden 45点路线保持一致。范围与验证证据见[代码审查与修复验证](../worklog/archive/architecture/20261005-04-建图导航性能与日志代码审查.md)。

低障默认先避让，必要时才检查条件通行；新增 `non_low_ceiling_z` 与 `non_low_ceiling_known.raw` 保留独立净空证据，原分类和 `lethal` 不改。`path.json` 增加端点条件与路线实际低障通行标记，主窗口和内嵌VTK同步显示。C++及真实地图回归通过，用户已认可，已与MVC重构共同归档；策略、类职责及复现命令见[低障优先避让与条件通行](docs/20260928-低障优先避让与条件通行.md)。

## C++职责与目录

`apps/pcdnav_cli.cpp`只装配输入输出、控制器与视图。公共模型位于`include/pcdnav/model/`；算法接口位于`algorithms/`，对应实现按前处理、局部地面、代价地图、碰撞/搜索/航点规划放在`src/algorithms/`。

| 目录 | 职责 |
|---|---|
| `src/controllers/` | 流水线与内嵌导航会话；配置和可变状态属于调用/实例。 |
| `src/views/vtk/` | 场景、相机和帧输出，RAII管理VTK窗口；通过同步回调消费模型。 |
| `src/backends/` | 自有grid_map/CSF适配与原生计算；上游实现仍在`third_party/`。 |
| `src/io/` | PCD、命令行/内嵌协议、导航与原生结果导出。 |

`pcdnav_algorithms`、`pcdnav_adapters`、`pcdnav_controllers`与`pcdnav_vtk_view`分别承载这些依赖。算法不包含控制器/视图，视图不调用规划。旧`pcdnav/core.hpp`及`pcdnav_core`保留兼容入口，新代码使用各职责头文件与目标。

独立本地算法配置：

```powershell
cmake -S native_nav -B native_nav/build-algorithms -G "Visual Studio 17 2022" -A x64 -DPCDNAV_BUILD_APPLICATION=OFF
cmake --build native_nav/build-algorithms --config Release -j 4
# 在已设置PCL/Boost运行库PATH的终端中运行
ctest --test-dir native_nav/build-algorithms -C Release --output-on-failure
```

该配置不构建CLI、第三方后端或文件IO。完整应用可用`-DPCDNAV_ENABLE_VTK=OFF`关闭项目视图，但PCL文件IO仍可能带入其自身VTK依赖；这两个配置的用途不同。正常Electron启动和默认构建命令保持不变。

C++分层重构已于2026-10-05通过用户验收并归档；目录边界、生命周期、兼容入口与验证见[C++核心分层与资源管理重构](docs/20261004-C++核心分层与资源管理重构.md)。

## 开源算法原生输出

在主窗口选择 `grid_map` 或 `CSF` 后使用原生输出操作，可直接检查算法原始结果。此模式固定采用对应上游版本的默认参数，不使用界面的车辆/定制建图参数，也不裁切输入 ROI。grid_map 导出原生高程栅格及 NaN 缺测；CSF 导出地面/非地面分类索引、对应点云和布料节点。仅排除算法不能处理的非有限坐标，并保留其原文件索引映射。

```powershell
.\native_nav\run.ps1 --pcd "PCD\maps\lio_park_GlobalMap.pcd" --native-output --ground-backend grid_map --export-dir "native_nav\validation\native_grid_map"
.\native_nav\run.ps1 --pcd "PCD\maps\lio_park_GlobalMap.pcd" --native-output --ground-backend csf --export-dir "native_nav\validation\native_csf"
# 完整真实地图计算、同一区域截图及旋转/平移/缩放验证
node native_nav/tests/check_native_output.js PCD/maps/lio_park_GlobalMap.pcd grid_map native_nav/validation/native_outputs_20260921/park_grid_map
```

`native_meta.json` 保存版本、实际默认参数、计数、输出文件及索引/矩阵布局说明。导出数据保留全量；显示点云可能抽样，局部相机核查不改变算法输入。原生高程/分类不含车辆致命、低障或高空语义，不能据此直接规划。现有“构建代价地图”仍走定制路线，原有 `03_model.png` 仅是适配后的模型阶段，不作为上游原生基线。

## 地图与高度语义

真实 PCD 在主仓目录 `PCD/maps`。以下命令均从主项目根目录运行，使用 `PCD/maps`：

```powershell
.\native_nav\run.ps1 --pcd "PCD\maps\lio_park_GlobalMap.pcd" --mode full --costmap-only
```

管线按以下顺序工作：

1. 读取原始离线点云，并可用 `--roi "xmin,ymin,xmax,ymax"` 限制当前离线局部区域。
2. 默认关闭体素降采样（`--voxel 0`），可按需启用；按邻域点数过滤孤立点，剔除点仅供调试，不参与拟合、地图范围和净空计算。
3. 选择地面后端：`local` 在 XY 地面块内拟合局部面；`grid_map` 使用上游格内欧氏聚类与最低簇均值高程；`csf` 使用上游布料模拟及地面索引。模型存在但没有真实地面观测的位置，不直接变成可通行地面。
4. `local` 保留粗 RANSAC 严格种子与区域生长局部面，允许连续上下坡。外部后端直接使用自身模型，不重跑本地 RANSAC。原始代价格高度取支撑半径内真实地面点的来源模型；后续小孔补全独立记录推断来源，重新分类不会把新分类点反复作为证据。
5. 分离地面内点与非地面点，地面点不作为实体障碍投影到代价图。随后只在非地面点集合中执行一次二次孤立点去噪；被剔除点不参与实体证据，但前处理确定的扫描范围不缩小，外沿可能保留未知格。
6. 为每个有地面支撑的地图格保存实际 `ground_z = g(x,y)`；相对高度图只用于调试，不替换地图坐标 Z。
7. 非地面点按高度独立写入低障、致命、高空层，同一栅格可同时含多层。障碍高度参考最多从3m内最近的连续受支撑道路区域取得；无参考、近似等距但高度冲突，或低于参考的实体保留为待判定，不因缺少同格地面而丢弃。障碍参考高度不代表可通行支撑，也不会扩展未知区域为可行地面。默认关闭膨胀及地形超限判定。分类后分别运行近地点归一、疑似残影剔除；两个审核步骤只处理有同一道路地面支撑且满足各自规模/高度/邻居门槛的待定分量，拒绝原因独立统计。
8. 对完整8邻域封闭、最多9格、长宽均不超过1m的纯未知小孔进行一次补全。边界须无实体、具有同一道路的可靠地面来源，局部面在目标XY的预测差不超过分类容差。真实近地点先按障碍地面参考半径核对是否来自同一已审核边界，随后补格仍受原地面支撑半径限制；其余格再按边界局部面推断。按边界顶部最小值检查车辆净空。原值、外部缺测、障碍和大孔不改，补全格不参与递归扩展。
9. 若请求规划，生成带实际 Z 的路径并检查车辆姿态。

区域生长按共享边界高度与法向检查折坡连续性，不将正常坡面中心的高差作为台阶；有完整同层点时用完整层约束局部拟合，保留墙脚混层的同层子集。已通过20度上下折坡、低台阶/墙体检查、两份真实地图来源高度核验和内嵌 VTK 交互检查；这不代表全图地面语义已验收。无支撑实体及实际上下重叠回波仍可能待定；最新验证数据及截图保存在 `native_nav/validation/slope_pending_20260916/`。

车辆的底部位于当前位置地面 `g`，车体范围为 `g` 到 `g + H`，顶部净空检查至 `g + H + headroom`。`--inspect "x,y"` 可在三维调试图中显示该位置的固定尺寸车辆及这些高度。

## CLI

默认只建图；提供起点和终点、经由点，或使用 `--auto-goals` 时才执行规划。常用参数：

| 参数 | 含义 |
|---|---|
| `--mode full\|debug` | `full` 无 VTK 弹窗；`debug` 逐步弹窗。`--debug-vtk` 等同于 `--mode debug`。 |
| `--pcd 路径` | PCD 文件路径。 |
| `--roi "xmin,ymin,xmax,ymax"` | 从全局离线地图中选择当前局部区域。 |
| `--resolution`、`--voxel` | 代价图分辨率和降采样体素边长。 |
| `--ground-backend local\|grid_map\|csf` | 选择实际运行的 C++ 地面后端，默认 `local`。 |
| `--grid-cluster-tolerance`、`--grid-min-cluster-points` | grid_map 格内聚类距离（默认0.15m）与最小簇点数（默认2，适配真实地图稀疏路面；仍校验原簇高度范围和邻域平面方向）。 |
| `--csf-resolution`、`--csf-threshold` | CSF 布料粒子间距（默认0.5m）与地面分类阈值（默认0.12m）。 |
| `--csf-rigidness`、`--csf-iterations`、`--csf-no-slope-smoothing` | CSF 刚性1–3（默认2）、迭代数（默认500），可关闭坡面后处理。 |
| `--ground-voxel`、`--ground-inlier`、`--support-radius`、`--max-step` | 局部地面块、平面内点、地面支撑和地形落差阈值。 |
| `--vehicle "L,W,H,headroom"` | 车辆长、宽、高和顶部余量。 |
| `--start "x,y[,yaw]"`、`--goal "x,y[,yaw]"`、`--via "x,y"` | 规划点；`--via` 可重复。 |
| `--planner hybrid\|grid` | 默认 `hybrid`；`grid` 仅输出栅格参考路径。 |
| `--allow-reverse`、`--min-turn-radius`、`--safety-margin` | 倒车、转弯半径和安全余量。 |
| `--screenshots 目录` | 保存各个 VTK 阶段 PNG（含分离后二次去噪对照），不弹窗。 |
| `--threads 0\|1..64` | 线程上限；0自动最多8，1串行。无OpenMP时退回串行；仅实际并行阶段使用，16不保证快于8。 |
| `--time-limit` | 单次路径搜索时间上限（秒），默认6；UI提供0.1–120。多路段、Hybrid回退和低障重试会累计。CLI保留原有正数范围。 |
| `--max-expansions` | Hybrid A*每次搜索扩展上限，默认150000；UI提供1000–5000000，CLI保留1–10000000。栅格A*不受此节点预算限制。 |
| `--post-noise-radius`、`--post-noise-min-neighbors`、`--no-post-noise` | 分离后非地面点二次去噪，默认半径0.35m、最少邻居3；最后一项关闭该阶段。 |
| `--noise-radius`、`--noise-min-neighbors` | 去噪邻域半径及最少邻居数，默认0.35m、3；稀疏地图需按点距调整。 |
| `--ground-classify` | 地面点分类容差，默认0.06m，与拟合容差0.12m分开。 |
| `--no-ground-completion` | 关闭默认启用的小孔补全，用于同地图前后验证。 |
| `--inflate` | 显式启用膨胀；默认关闭，主程序构建基础代价地图。 |
| `--terrain-limits` | 显式启用拟合高差的地形超限启发式；默认关闭，避免把块间拟合误差直接判为真实台阶。 |
| `--obstacle-ground-radius` | 障碍高度参考的邻域搜索半径，默认3m；仅选择最近连续道路地面，不会填充未知可通行空间。 |
| `--save-png 路径` | 保存代价图顶视 PNG。 |
| `--export-dir 目录` | 导出 UI 所需的地图、路径、地面高度和分步点云。 |

后端源码固定版本和本地适配见 [third_party/README.md](third_party/README.md)。主窗口在建图前选择后端，参数按所选后端展开；切换后需重新构建。结果标签使用导出的实际后端信息，后端参数与显示选项自动保存，地图路径、ROI、点位仍不保存。

内嵌 VTK 的“后端地面模型”阶段显示当前算法模型：自实现显示局部平面，外部显示原生高程或布料点；分割阶段仍可查看地面与非地面。`meta.json` 保留 schema 2 并增加后端版本、参数、`ground_model_cell`、`ground_evidence`。外部模型来源与 RANSAC 块分开，`terrain_observed.raw` 区分模型格是否有真实地面观测；`terrain_height.bin` 保存完整模型栅格（行优先、小端float64、保留NaN），`stage_model.xyz` 是显示用模型点。

真实地图验证命令（必须先完成当前三后端构建）：

```powershell
node native_nav/tests/check_navigation.js PCD/maps/lio_park_GlobalMap.pcd native_nav/validation/backends_20260921/park_csf csf
node native_nav/tests/capture_roi_stages.js native_nav/validation/backends_20260921/park_csf/roi PCD/maps/lio_park_GlobalMap.pcd csf "103.9509773,200.7821655,24"
node native_nav/tests/compare_backends.js # 六组结果、改造前基准和ROI齐备后生成对照页
node electron_app/check_backends_ui.js # 真实Electron：隔离配置验证三后端与重启恢复
```

截图相机聚焦不会裁剪原始输入或重新拟合；同一区域的11个阶段保存在输出目录及 `ROI阶段截图索引.html` 中。仅有离线点云而没有人工标注，统计与成功路线不能作为整幅地图的地面识别精确率。

旧两图三后端阶段对照已作为过程产物清理；可按上方命令重新生成。旧主窗口验证脚本可通过PCDNAV_UI_PATH_JSON或PCDNAV_UI_LOCAL_PATH_JSON等后端变量指定新的路径JSON，避免依赖旧默认产物。grid_map 的项目默认最少2点适配稀疏地面；CSF 的0.12m地面阈值较宽，不能单凭绿色更多判定更好，自实现继续默认。自动选点找不到安全候选时仍导出地图，方便手动检查。

PowerShell 会将未加引号的逗号表达式拆成数组，因此所有含逗号的 CLI 值都要加引号：

```powershell
# full：无弹窗，指定起终点和车辆
# 下行仅说明参数格式；起终点、车辆参数和 ROI 必须按已确认的地图与可通行区域填写
.\native_nav\run.ps1 --pcd "PCD\maps\lio_park_GlobalMap.pcd" --mode full `
  --start "<起点X>,<起点Y>,<起点朝向>" --goal "<终点X>,<终点Y>,<终点朝向>" `
  --vehicle "<车长>,<车宽>,<车高>,<顶部余量>" `
  --planner hybrid --export-dir "native_nav\out\park"

# 只构建离线代价图并保存调试截图；ROI 按确认的局部区域附加为 --roi "xmin,ymin,xmax,ymax"
.\native_nav\run.ps1 --pcd "PCD\maps\lio_garden_GlobalMap.pcd" `
  --mode full --costmap-only --screenshots "native_nav\validation\real"

# debug：每一步打开 VTK 窗口，关闭当前窗口继续
.\native_nav\run.ps1 --pcd "PCD\maps\lio_park_GlobalMap.pcd" --mode debug --auto-goals
```

## full 与 debug 的处理阶段

VTK 弹窗使用轨迹球相机：左键拖动旋转，中键或 Shift＋左键平移，滚轮或右键拖动缩放，R 重新适配视野。关闭当前窗口进入下一阶段。鼠标操作验证脚本为 `native_nav/tests/check_vtk_mouse.ps1 -TargetProcessId <点云进程ID> -OutputDir <截图目录>`，会操作指定窗口并保存前后截图。

`full` 运行完整管线但不打开 VTK 窗口；指定 `--screenshots` 时以离屏方式保存阶段图。`debug` 依次显示并等待关闭：

1. 原始离线地图点云。
2. 体素降采样点云。
   随后显示去噪对照，红色为剔除点；内嵌界面另有仅显示剔除点的阶段。
3. 局部地面候选与每个局部平面块边界。
4. 绿色地面内点与红色非地面点（分离结果）。
   随后是分离后二次去噪对照：红色为剔除的非地面点；地面点保持不变。
5. 非地面点的相对高度；仅此图的 Z 是相对高度。
6. 独立审核视图：近地点归一、疑似残影剔除、封闭小孔补全；补全证据中绿为原支撑、青为真实近地点恢复、黄为无点推断。
7. 保留真实 `ground_z` 起伏的三维代价地图、车辆体和顶部净空体。
8. 代价地图顶视图与带 Z 的离线路径。

VTK 图中使用高度着色显示当前点云；局部平面、路径、代价图分类、车辆车顶与净空上界都有独立颜色和文字。点云与栅格只为显示而抽样，计算结果不受该抽样影响。

## 规划限制

默认 Hybrid A* 会按车辆足迹、地面高程、净空与最小转弯半径搜索。若某段 Hybrid 搜索失败，程序可回退到同样经过车辆足迹碰撞检查的栅格参考路径，并在结果中标记回退；这条参考路径**不保证满足最小转弯半径**，不得直接用作车辆控制轨迹。显式 `--planner grid` 也有此限制。

`--auto-goals` 仅用于默认流程验证：它从最大车辆安全连通域中取最长的水平或垂直安全直线段，不再用全图最远两点制造无法转弯的端点。实际跨区域导航应在主窗口点选起终点和中间点。

## Electron UI

`electron_app` 调用本 CLI。从当前工作树根目录、Electron 依赖已安装时：

```powershell
Set-Location .\electron_app
$env:PCDNAV_CLI = (Resolve-Path "..\native_nav\build\bin\Release\pcdnav_cli.exe")
npm run start
```

UI 可选择 PCD、配置局部区域和车辆参数、点选起终点/经由点/车高检查点。VTK 三维画面显示在主窗口内：左键旋转，中键或 Shift＋左键平移，滚轮或右键缩放。阶段选择、类别勾选和视角操作复用已计算的结果，不再打开独立 VTK 窗口。

默认地面拟合块为6m，代价栅格仍为0.2m，降采样关闭。主程序不计算膨胀和地形超限；CLI可显式恢复对应功能。`layer_mask.raw`保存每格并存层，旧`region.raw`仅为规划与兼容摘要。三维代价视图用真实XYZ显示分类实体点；顶视按已勾选层显示颜色，关闭致命层后可看到同格高空层。未知地面与未定高度实体仍不放行规划。隐藏任何类别均不会改变碰撞计算。

内嵌显示由原生 C++ VTK 离屏渲染，Electron 通过本地子进程管道发送操作并显示返回帧；主程序退出或更换地图时释放渲染进程。CLI 原有 `--debug` 分步弹窗仅作为独立命令行调试入口保留。

内嵌交互回归（工作树根目录，真实 park 地图）：

```powershell
node electron_app/test_map_state.js
node electron_app/test_vtk_ipc.js
node native_nav/tests/check_embedded.js "PCD/maps/lio_park_GlobalMap.pcd" "native_nav/validation/embedded_check" --full
```

最后一个检查保存交互前后帧，验证旋转、平移、缩放、图层和阶段切换，且显示操作不改变计算图层。省略 `--full` 时使用脚本内固定的 park 局部区域。附加 `--focus "x,y,视野高度"` 可检查同ROI六阶段；聚焦窗口先选择完整点云，再应用每图层220000点显示上限，切阶段保持视野。拖动/缩放恢复全图显示点，重置回全图；计算点云与导出保持不变。

## 当前真实地图验收状态

内部小孔补全在真实 garden 全图恢复41格：7格有真实近地点支撑，34格为受限推断。其余1,268,380格逐格保持不变，低障、车体、高空和待定实体点云逐字节一致。中央示例7格均恢复，其中6格由2个保留近地点提供支撑、1格为推断；大缺测和贴障缺口仍保留。旧六阶段对照已清理，结论保留于归档记录，文件可从Git历史恢复。默认车辆15.4m短段及同图重复规划通过；原五点首段仍未找到有效路线。

补全来源导出为 `completion_kind.raw`（0未补、1真实近地点恢复、2无点推断）及稀疏 `ground_completion.json`（来源格、真实点、局部面、预测误差、原未知值）。`ceiling_known.raw` 的0/1/2仍表示原未知/开放/有限顶面，3/4表示推断开放/有限顶面。主窗口“补全标记”只切换显示，点选日志保留推断语义；VTK可选择“地面补全证据”。

同图补全一致性复核：`node native_nav/tests/check_ground_completion.js <关闭补全导出目录> <开启补全导出目录>`。局部阶段截图使用 `check_embedded.js` 的 `--full --focus "x,y,视野高度"`，只聚焦显示，不以裁剪输入重新拟合代替原图验证。

代价地图对低数量零散待定点做局部归一：完整八邻接分量最多4格、12点，已有地面支撑，所有点相对来源面只存在小负高差（默认6～12cm），每格至少5个同道路分量的可靠邻格。同格低障/车体障碍不归一，高空实体独立保留。不改变地面高程或扩大支撑；原始XYZ保存为 `layer_normalized_ground.xyz`，数量见 `normalized_ground_points`。大灰区与明显高差仍保留待定。

对未归一的小分量追加疑似残影剔除：仍限4格/12点、同一道路地面支撑、无低障/车体/地形超限；各格至少4个可靠邻格且整簇平均至少5个，点必须低于来源面，负差上限为 `min(max_step, inlier_threshold + classification_threshold, 0.18m)`。只从代价地图移除，不写成新地面、不改原始PCD。`layer_removed_ghost.xyz` 与 `removed_ghost_points` 保存原始坐标和数量，主窗口“剔除点”阶段以橙色显示；孤立噪声仍为红色。真实图与同位置截图见 `native_nav/validation/ghost_cleanup_20260920/`。

地图构建时，邻块连续性优先比较共享边界上已验证的局部细面，证据不足才回退粗平面检查；避免粗拟合偏差将真实连续地面整块排除。初次粗面拟合与恢复锚点不变。验证资料保存在 `native_nav/validation/ground_seed_20260916/`，其中混层低包络/RANSAC试验未通过真实图验收，已撤回；剩余贴地待定点仍需处理，不能仅隐藏灰色图层。

区域生长使用同层原始点、法向和边界高度连续性建立局部面，允许沿缓坡上升和下降。实际地面高程的来源由 `ground_patch`、`ground_surface` 记录；局部面索引为 `-1` 时使用严格粗面种子对应的基准面。高度支撑仍受真实地面点的原有 `support_radius` 限制，不能用障碍物参考半径填充可通行区域。新版验证保存在 `native_nav/validation/region_growing_20260916/`，中间候选目录仅用于诊断，不代表最终验收。

多高度层及墙体保留验证在 `native_nav/validation/multilayer_review_20260916/`。park/garden真实局部与全图均已处理；park局部265格、garden局部742格同时保留致命和高空层。无同格地面的实体不再直接丢弃，无可靠高度参考的点保持未定高度并阻挡通行。原生内嵌交互及CTest通过，地面语义仍需具体区域复核。

本次去噪与地面约束验证保存在 `native_nav/validation/ground_revision_20260916/`：包含park/garden同一局部区域前后对比、两张真实地图全图结果及Electron内嵌截图。默认膨胀数据全零，CTest及内嵌协议检查通过。6m比4m更容易因覆盖不足保留未知；孤立点过滤也可能删除真实稀疏回波，需结合剔除点视图调整参数。局部水平几何不能完全区分地面与屋顶，不作零误判保证。

当前真实地图局部导航验证：park 自动路径约 10.85m、garden 约 15.4m，均为 Hybrid A* 非回退路径；park 手动三点约 7.35m。主窗口路径、局部地面叠加固定车高及 PNG 导出通过，上述为历史验证记录，对应旧导出已清理；当前测试见docs中的统一参数与0.2m报告。长距离绕障、多弯道和逐区域地面语义仍需独立验证。

实体占据与高度分类分开保存：`occupied.raw` 保留非地面实体投影，`layer_mask.raw` 的第7位表示已占据但高度待定，第5位表示未确定空间。两者在主窗口独立勾选；高空实体不自动等同致命，待定高度仍保守阻挡规划。

局部地面拟合失败时，依次用原低分位的1/3、1/6重试（默认30%→10%→5%）；保留原有效平面，恢复面仍须通过原质量门槛及邻接可靠地面的连续性检查。导出中的 `recovered_ground_patches` 记录恢复块数。每个 patch 可选的 `local_surface_grid` 按行优先保存细格区域生长结果：`null` 是没有通过验证的局部面；有效单元含局部平面系数、RMS、内点比例和原始支持点数。顶层的 `local_surface_cells` 统计有效细格数，`ground_model` 说明高度模型。粗 RANSAC 平面字段继续保留，兼容已有 UI；细格局部面不会将低障直接归为地面。

## 真实地图导航全流程检查

自动演示先检查完整车体和净空，再在最大安全连通域内选择连续直线路段，不更改代价地图，也不启用膨胀。手动多点规划仍使用原 Hybrid A*；导出 `fallback=true` 仅表示参考路径，不能当作车辆曲率路径。

```powershell
node native_nav/tests/check_navigation.js PCD/maps/lio_park_GlobalMap.pcd native_nav/validation/navigation_20260920/park_auto
node native_nav/tests/check_navigation.js PCD/maps/lio_garden_GlobalMap.pcd native_nav/validation/navigation_20260920/garden_auto
```

检查会要求 Hybrid A* 成功且未回退，核对路径高程和 PNG 导出。主窗口手动多点验证坐标见主目录 README。
