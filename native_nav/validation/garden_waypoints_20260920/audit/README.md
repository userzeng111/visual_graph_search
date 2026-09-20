# garden 多点规划原生只读诊断

## 复验结果

本诊断直接编译当前 `native_nav/src/planner.cpp`，并链接现有 `pcdnav_core.lib` 从真实 garden PCD 重建内存代价地图，不回读 JSON 高度数组，不修改产品源码或用户导出目录。

- 原始点 3351739、过滤点 3306066、地面点 588374、地图 1309×969，与用户日志一致。
- 路径点顺序为起点、三个中间点、终点。第三个路径点即中间点 2：`67.14963070044503,-1.5158317112092163`。
- 未提供航向时，原程序强制使用通往下一点的 `-142.554882905°` 进行吸附，2 米内没有通过的位姿。
- 原坐标按 1° 间隔扫描 360 个朝向，全部未通过车体检查。
- 保留相同地图、车辆尺寸和 2 米限制，46 个扫描朝向存在可用位姿；最近候选为 `67.4545661926,-1.9837890625,158°`，仅移动 `0.558542511381 m`。
- 原 `planWaypoints` 完全复现“第 3 个路径点无法在 2 米范围内吸附到有效车辆位姿”，已接受 2 点、`failed_segment=-1`，未开始分段搜索。

## 根因与边界

`planWaypoints` 将空航向临时推断为下一点方向；`snapPose` 只检查该朝向。后续 `planHybrid` 却对空航向目标使用 `require_goal_yaw=false`。前置检查比实际目标要求更严格，导致假拒绝。

建议空航向检查允许候选朝向，显式提供航向仍保持硬约束；所有候选必须经过现有整车足迹与净空检查。不能通过忽略低障、缩小车身、扩大吸附半径解决本例。上述结果仅证明该路径点附近存在车辆可放置位姿，未证明五点之间曲率路径已连通。

另一个独立问题：`snapPose` 找到首个方形搜索环即返回，不能保证选中整个半径内欧氏距离最近的位姿；它不是本例吸附失败原因。

运行记录见 `native_result.log`；重跑命令（仓库根目录）：

```powershell
cmake --build native_nav/validation/garden_waypoints_20260920/audit/build --config Release
$env:PATH = 'D:\DevTools\PCL 1.12.1\bin;D:\DevTools\PCL 1.12.1\3rdParty\VTK\bin;D:\DevTools\PCL 1.12.1\3rdParty\Boost\bin;D:\DevTools\PCL 1.12.1\3rdParty\OpenNI2\Redist;' + $env:PATH
& native_nav/validation/garden_waypoints_20260920/audit/build/bin/Release/garden_snap_audit.exe PCD/maps/lio_garden_GlobalMap.pcd
```
