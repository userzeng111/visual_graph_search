# Electron 日志与 VTK 显示修复验证

本报告记录首轮实现；用户随后要求点大小直接对应像素，已修正并同步。当前点大小和Release版本见[统一像素点径验证](20261004-VTK统一像素点径修正与验证.md)，下文倍率规则不再作为当前使用说明。

日期：2026-10-04。状态：日志与阶段说明修复保留；点大小经像素规则修正后，用户明确验收通过并同意收口，已归档。

## 修复结果

- 日志使用真实换行；stdout/stderr 独立按 UTF-8 完整行处理，保留无换行末行。具体失败原因自动展开，已实时输出的日志不再整段重复；阶段进度继续更新，VTK 错误转换为可读信息并立即返回。
- 内嵌 VTK 新增“点大小”滑块，范围 0.5–4.0×，默认 1.0×，实时刷新并自动保存。普通建图阶段与开源后端原生输出共用；切阶段及重启后保持。该设置不进入建图参数或地图签名，不改变网格面、车辆、路线样式。
- 完整阶段说明移至画面上方的可换行、可滚动区域；图中保留简短标题。图例、统计、待定阻挡、低障条件通行及原生输出不可规划等说明保留。操作说明折叠，窄窗口打开日志后仍能查看地图与文字。

## 验证

| 检查 | 结果 |
|---|---|
| Node：pipeline_config、mvc、map_state、settings、vtk_ipc、logs | 6 组通过；统一流程配置仍为 50 项，显示倍率独立保存 |
| Release 构建与 CTest | 构建成功；ground、planner、adapter、native_output、noise、parallel、cli 共 7/7 通过 |
| 日志契约 | 中文 UTF-8 跨块、stderr 末行、阶段协议、READY 后半截帧、VTK 具体错误、去重通过 |
| 真实 VTK 服务 | raw、post_noise、normalized_ground、costmap 的 1×/4×帧不同；旧六段命令恢复默认后图像完全相同；ground_completion 网格显示不受倍率影响 |
| 非法倍率 | 服务边界与直接 C++ 命令均拒绝越界、NaN、多余字段 |
| 真实 Electron | 缺失 PCD 失败只显示一次具体错误并展开日志；随后 local ROI 建图成功 |
| 复用规划 | park 从 (112,263.4821655) 至 (118,263.4821655)，Hybrid 曲率路线 4 点、约 5.9m，复用地图成功 |
| 普通与原生输出 | local ROI 与完整 park CSF 原生输出均支持即时点大小调整；切阶段保持、快速连续输入可用 |
| 布局与重启 | 986×678 内容视口，日志展开、完整说明可读；原生长说明可滚至末尾；重启恢复 2.5×；无页面脚本异常 |

本轮普通建图使用 park ROI `110,248,122,268`、local 后端和默认 0.12m 拟合/0.06m 分类容差；CSF 原生输出使用完整 3,471,203 点和原入口固定上游参数。没有重复整图多后端算法矩阵，也不将此结果视为任意路线已通过导航验收。

修复前后同参数对照：10 份 raw 与 path.json 逐字节一致，meta.json 除两项实测耗时外的字段及数组一致。同一次建图中调节点大小及切阶段前后，全部 12 份地图/路径文件逐字节一致。原始 park/garden PCD 摘要与修复前一致；用户正式 settings.json 未变，测试窗口使用独立 userData。

## 正常启动入口

已将验证通过的 CLI 与核心静态库同步至常规 `native_nav/build`。默认服务解析出的 CLI 路径与新程序摘要一致：

- CLI：`native_nav/build/bin/Release/pcdnav_cli.exe`
- SHA256：`78693227319ae12a5b9ea802d16f6a085fe9c45dcd8a9e3ac8e4c77e05e0779b`

原运行窗口保留，当前内存仍是旧会话。关闭主窗口后，在仓库根目录运行 `.\start_pcd_nav.cmd`，选择 PCD 并重新构建地图；本次无需再加 `-Build`。旧 CLI 同目录改名备份为 `pcdnav_cli.before_ui_feedback_20261004.exe`，本轮未中断用户进程。

## 证据与复跑

- [真实界面验证与 9 张截图清单](../validation/electron_ui_feedback_20261004/ui/verification.json)
- [窄窗口普通阶段](../validation/electron_ui_feedback_20261004/ui/04_narrow_post_noise.png)、[原生长说明滚动到底部](../validation/electron_ui_feedback_20261004/ui/08_native_description_scrolled.png)
- [14 帧真实 VTK 检查](../validation/electron_ui_feedback_20261004/display/summary.json)
- [前后地图数据对照](../validation/electron_ui_feedback_20261004/map_comparison.json)
- [CTest 结果](../validation/electron_ui_feedback_20261004/ctest.log)、[Release 同步摘要](../validation/electron_ui_feedback_20261004/release_sync.json)
- [日志链路检查](../validation/electron_ui_feedback_20261004/log_fix/日志链路验证.md)、[IPC 与模型检查](../validation/electron_ui_feedback_20261004/contract_checks/results.md)

仓库根目录可运行以下针对性回归，真实显示检查会启动并关闭自己的 CLI 会话：

```powershell
node electron_app/test_logs.js
node electron_app/test_settings.js
node electron_app/test_map_state.js
node electron_app/test_vtk_ipc.js
node electron_app/test_mvc.js
node electron_app/test_pipeline_config.js
node electron_app/check_display_controls.js
```

## 保留事项

实测再次发现 CLI 中文文件路径已有编码问题：静态中文日志及 UTF-8 分块正常，含中文的文件名仍可能在 CLI 参数/文件接口边界损坏。继续保留在[CLI 中文路径任务](../../worklog/active/pcd_nav/20260921-16-CLI中文导出路径编码.md)，本轮不宣称支持任意 Unicode 路径。

小簇去噪、源网格和参考歧义保护保持；本轮未修改建图与规划算法。本次界面已获用户验收；此前连续灰区及更广路线任务仍待验收。

## 验收与提交范围

2026-10-04用户明确确认“验收通过，可以收口”。任务06与07已归档至 worklog/archive/ui；本次提交仅包含日志、点径及阶段说明的生产代码、测试和文档。上述实测基于包含待验收算法优化的本地工作区（50项流程配置），本次显示设置不属于建图配置。小簇、源网格与参考歧义算法改动保留在原工作区及active任务，未并入此次提交。针对拆分后的提交内容另做独立构建和回归检查，收口证据保存在 native_nav/validation/ui_closeout_20261004。

独立提交核验已通过：基线49项建图配置下6组Node回归、Release构建、7/7 CTest及19帧真实显示检查全部成功，不依赖未提交的小簇/参考保护代码。日常使用的共用Release未被此隔离校验程序替换。
