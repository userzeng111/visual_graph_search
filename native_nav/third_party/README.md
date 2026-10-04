# 第三方地面后端源码

本目录只保留构建离线代价地图所需的固定版本源码，不含上游 `.git`、示例、ROS 节点或二进制。

| 目录 | 上游 | 固定提交 | 许可证 | 本地适配 |
| --- | --- | --- | --- | --- |
| `grid_map` | https://github.com/ANYbotics/grid_map | `cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4` | BSD-3-Clause，见 `grid_map/LICENSE` | 移除 ROS/YAML 参数和日志；保留 `grid_map_core` 与 `GridMapPclLoader` 的格内欧氏聚类、最低簇均值。参数由 `NativeParameters` 注入；修复 loader/processor 参数不同步、边界 `getIndex()` 未检查及百万空格分配。 |
| `csf` | https://github.com/jianboqi/CSF | `d5952dade8011136a40544d78d970c8c959a10ba` | Apache-2.0，见 `csf/LICENSE` | 增加一次布料模拟同时返回地面索引和内存布料点的接口，避免上游默认导出写入工作目录；实例持有线程数，仅点转换与稳定逐点分类使用OpenMP。布料迭代及相邻粒子约束维持串行；原生输出实例默认1线程。 |

上游算法输出只是地面候选或高程模型。车辆可通行性、多高度障碍、净空、未知区域和规划仍由 `CostmapAdapter` 统一处理。

## 本项目外围审核与参数选择

- 固定 `grid_map` 提交的 [原始 `parameters.yaml`](https://github.com/ANYbotics/grid_map/blob/cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4/grid_map_pcl/config/parameters.yaml) 配置为 `cluster_tolerance=0.05`、每簇最少 4 点、每格最少 4 点、分辨率 0.1m。本项目运行默认值为 0.2m 代价图、`cluster_tolerance=0.15`、最少 2 点；这是 park 真实道路密度验证后的项目参数，并非声称上游默认值。统计与完整图回归见 [`../validation/backends_20260921/grid_density_roi.json`](../validation/backends_20260921/grid_density_roi.json)。
- `GridMapPclLoader` 仍实际执行上游的格内欧氏聚类及最低簇均值选择。其结果进入代价地图前，外围只审核选中原簇的垂直跨度，并以相邻高程模型的二维连续支撑和方向拒绝竖墙；这些检查不重跑本项目局部 RANSAC，也不把无观测模型格放行。
- `NativeClusterEvidence` 只保留高度范围、均值、点数和有效标志。已删除不参与审核的 XY 范围累计，减少全图每格证据的 4 个浮点字段，避免约三百万格地图保留无用内存。
