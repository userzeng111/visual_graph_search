'use strict';

const assert = require('assert/strict');
const fs = require('fs');
const path = require('path');
const vm = require('vm');

const root = __dirname;
const pipeline = require('./pipeline_config');
const { mapSignature } = require('./services/pipeline_data');
const modelSource = fs.readFileSync(path.join(root, 'models', 'app_model.js'), 'utf8');
const modelContext = vm.createContext({ PcdNavPipeline: pipeline });
vm.runInContext(modelSource, modelContext, { filename: 'models/app_model.js' });
assert.equal(typeof modelContext.PcdNavMVC.createModel, 'function', 'Model 应能在没有 DOM、Electron 和 bridge 的 Node 环境加载');

const first = modelContext.PcdNavMVC.createModel();
const second = modelContext.PcdNavMVC.createModel();
first.state.pcd = 'D:/maps/first.pcd';
first.setFormSnapshot({
  values: { veh: '2,1,1.5,0.4', groundBackend: 'csf', res: '0.2', voxel: '0', supportRadius: '0', roi: '0,0,1,1', radius: '4', margin: '0.2', planner: 'hybrid', vtkPointSize: '3', vtkPointScale: '2.5', processingThreads: '16', timeLimit: '12.5', maxExpansions: '250000' },
  checks: { reverse: true, smooth: false, csfSlopeSmoothing: false },
  regionMask: 31, overlayMask: 27, panel: 'dbg', details: { 'pipeline-stage-preprocess': true, vtkSettings: false },
});
first.setWaypoints({ start: '1,2', goal: '3,4', via: '2,3\n', inspect: '5,6' });

const request = first.pipelineOptions();
assert.equal(request.pcd, 'D:/maps/first.pcd');
assert.equal(request.embeddedView, true);
assert.equal(request.groundBackend, 'csf');
assert.equal(request.vehicle, '2,1,1.5,0.4');
assert.equal(request.start, '1,2');
assert.equal(request.goal, '3,4');
assert.deepEqual(Array.from(request.via), ['2,3']);
assert.equal(request.inspect, '5,6');
assert.equal(request.allowReverse, true);
assert.equal(request.noSmooth, true);
assert.equal(request.csfSlopeSmoothing, false);
assert.equal(request.voxel, 0, '数值零必须保留并转换为数字');
assert.equal(request.supportRadius, 0, '合法的零支撑半径必须保留');
assert.equal(request.processingThreads, 16, '建图线程应传入下一次建图请求');
assert.equal(request.timeLimit, 12.5, '规划时间预算应传入后续请求');
assert.equal(request.maxExpansions, 250000, 'Hybrid A*扩展预算应传入后续请求');
assert.equal(request.roi, '0,0,1,1', 'ROI 应参与本次地图构建请求');
assert.equal(request.vtkPointSize, undefined, 'VTK 点大小只影响模型显示，不得进入建图请求');
assert.equal(mapSignature(request), mapSignature({ ...request, vtkPointSize: '20' }),
  'VTK 点大小变化不得污染地图签名或触发重建');
assert.equal(mapSignature(request), mapSignature({ ...request, processingThreads: '32', timeLimit: '30', maxExpansions: '500000' }),
  '性能参数变化不得使地图失效');

const automatic = first.pipelineOptions(true, false);
assert.equal(automatic.autoGoals, true);
assert.equal(automatic.start, undefined);
assert.equal(automatic.goal, undefined);
assert.deepEqual(JSON.parse(JSON.stringify(first.settingsSnapshot())), {
  values: { veh: '2,1,1.5,0.4', groundBackend: 'csf', res: '0.2', voxel: '0', supportRadius: '0', radius: '4', margin: '0.2', planner: 'hybrid', vtkPointSize: '3', processingThreads: '16', timeLimit: '12.5', maxExpansions: '250000' },
  checks: { reverse: true, smooth: false, csfSlopeSmoothing: false },
  regionMask: 31, overlayMask: 27, panel: 'dbg', details: { 'pipeline-stage-preprocess': true, vtkSettings: false },
});
assert.equal(first.settingsSnapshot().values.roi, undefined, 'ROI 不应进入持久化设置');

first.resetForPcd('D:/maps/second.pcd');
assert.equal(first.state.navView, null, '切换 PCD 必须清空已建模型状态');
assert.equal(first.state.waypoints.start, '', '切换 PCD 必须清空路径点');
assert.equal(second.state.pcd, '', '不同 Model 实例不能共享 PCD 状态');
assert.equal(second.state.form.values.groundBackend, undefined, '不同 Model 实例不能共享参数');
assert.equal(second.state.waypoints.goal, '', '不同 Model 实例不能共享路径点');

const serviceSource = fs.readFileSync(path.join(root, 'services', 'pcd_navigation_service.js'), 'utf8');
const dataSource = fs.readFileSync(path.join(root, 'services', 'pipeline_data.js'), 'utf8');
for (const [name, source] of [['navigation service', serviceSource], ['pipeline data', dataSource]]) {
  assert.doesNotMatch(source, /require\s*\(\s*['"]electron['"]\s*\)/, `${name} 不得依赖 Electron`);
  assert.doesNotMatch(source, /\b(?:document|window)\s*\./, `${name} 不得依赖浏览器界面`);
}
const viewSource = fs.readFileSync(path.join(root, 'views', 'app_view.js'), 'utf8');
assert.doesNotMatch(viewSource, /window\.pcdnav|ipcRenderer|child_process|\bspawn\s*\(/,
  'View 只处理界面展示，不应直接调用 bridge、IPC 或原生进程');

console.log('MVC 边界通过：Model 无 DOM 构造请求、独立实例状态隔离、服务与 View 依赖边界');
