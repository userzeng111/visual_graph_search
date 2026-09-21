# 三后端验证证据

入口：[三后端同ROI对照](三后端同ROI对照.html)、[实施报告](../../docs/20260921-三后端实施与验证.md)。

## 已归档

- 两张真实地图的六组导航摘要、路径、总览图及运行日志。
- 六组同ROI的66张阶段图、各组相机/阶段定义及截图日志。
- 主窗口三后端构图、真实鼠标选点与复用规划、VTK交互及非默认参数重启恢复的截图与JSON。
- `comparison.json`：旧local逐格兼容性、来源/多高度/未知边界检查及同ROI统计；`grid_density_roi.json`、`garden_visual_review.md`、`process_memory.json` 补充密度、识图和性能证据。
- 编译与CTest日志、park原用户坐标/原车辆约束的27点路径回归、grid_map最少4点未找到演示路线的失败日志。

完整输入PCD、各组 `meta.json`、`.raw/.bin/.xyz` 中间输出和改造前基准保留在本机相同验证目录，不纳入Git。原生exe在 `native_nav/build/bin/Release/pcdnav_cli.exe`，从源码构建；Git中的截图和摘要可以直接查阅，逐格比较需要完整输入与中间输出。

## 重建当前结果

在项目根目录构建后运行；要求本机已有 `PCD/maps/lio_park_GlobalMap.pcd` 与 `lio_garden_GlobalMap.pcd`：

```powershell
foreach ($mapName in @('park', 'garden')) {
    $pcdFile = "PCD/maps/lio_${mapName}_GlobalMap.pcd"
    $focus = if ($mapName -eq 'park') { '103.9509773,200.7821655,24' } else { '63,-18,24' }
    foreach ($backendName in @('local', 'grid_map', 'csf')) {
        $resultDir = "native_nav/validation/backends_20260921/${mapName}_${backendName}"
        node native_nav/tests/check_navigation.js $pcdFile $resultDir $backendName
        if ($LASTEXITCODE -ne 0) { throw '导航验证失败' }
        node native_nav/tests/capture_roi_stages.js "$resultDir/roi" $pcdFile $backendName $focus
        if ($LASTEXITCODE -ne 0) { throw '阶段截图验证失败' }
    }
}
node electron_app/check_backends_ui.js
```

`compare_backends.js` 还需 `baseline_park/baseline_garden` 的旧版完整导出。若本机没有，独立构建基线提交 `2c8fa8d`，以同一PCD、默认车辆/地图参数和 `--auto-goals --export-dir <对应baseline目录>` 生成；再运行 `node native_nav/tests/compare_backends.js`。不要把新版local结果复制为旧版基准。

脚本的 `focus NaN` 拒绝是主动输入校验测试；日志随后应有11阶段完成。截图中的点云采用显示抽样，实际建图保留全部经去噪后的输入点。自动演示的各后端端点不同；成功路线不代表全图任意两点均可达。CSF较宽的地面容差及原导航剩余问题详见实施报告。
