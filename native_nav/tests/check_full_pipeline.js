// 两张真实地图的端到端复现入口：复用已有检查脚本，不在这里实现任何算法。
'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {spawnSync} = require('node:child_process');

const root = path.resolve(__dirname, '../..');
const output = path.resolve(process.argv.find(value => !value.startsWith('--') && value !== process.argv[0] && value !== process.argv[1]) ||
  path.join(root, 'native_nav/validation/full_pipeline'));
const fixedOnly = process.argv.includes('--fixed-only');
const summaryOnly = process.argv.includes('--summary-only');
const cli = path.join(root, 'native_nav/build/bin/Release/pcdnav_cli.exe');
const maps = [
  {id: 'park', pcd: path.join(root, 'PCD/maps/lio_park_GlobalMap.pcd'), focus: '103.9509773,200.7821655,24',
    start: '90.25097732543945,139.68216552734378', goal: '90.25097732543945,156.68216552734378'},
  {id: 'garden', pcd: path.join(root, 'PCD/maps/lio_garden_GlobalMap.pcd'), focus: '63,-18,24',
    start: '24.654566192626959,-113.78378906249998', goal: '40.05456619262695,-113.78378906249998'},
];
const backends = ['local', 'grid_map', 'csf'];

assert(fs.existsSync(cli), '请先构建 native_nav 的 Release 版本');
for (const map of maps) assert(fs.existsSync(map.pcd), '缺少真实地图：' + map.pcd);
fs.mkdirSync(output, {recursive: true});

const pcl = process.env.PCDNAV_PCL_ROOT || 'D:/DevTools/PCL 1.12.1';
const env = {...process.env};
const pathKeys = Object.keys(env).filter(key => key.toLowerCase() === 'path');
const inherited = pathKeys.map(key => env[key]).filter(Boolean).join(path.delimiter);
pathKeys.forEach(key => delete env[key]);
env.PATH = [pcl + '/bin', pcl + '/3rdParty/VTK/bin', pcl + '/3rdParty/Boost/bin',
  pcl + '/3rdParty/OpenNI2/Redist', inherited].join(path.delimiter);

const commandLog = [];
function runNode(script, args) {
  const command = [process.execPath, script, ...args];
  commandLog.push(command);
  const result = spawnSync(command[0], command.slice(1), {cwd: root, env, encoding: 'utf8', windowsHide: true, timeout: 600000});
  if (result.error) throw result.error;
  if (result.status !== 0) throw new Error(command.join(' ') + '\n' + result.stdout + '\n' + result.stderr);
}
function runFixed(map, backend) {
  const dir = path.join(output, `fixed_${map.id}_${backend}`);
  fs.mkdirSync(dir, {recursive: true});
  const args = ['--pcd', map.pcd, '--ground-backend', backend, '--planner', 'hybrid',
    '--start', map.start, '--goal', map.goal, '--export-dir', dir, '--save-png', path.join(dir, 'costmap.png')];
  commandLog.push([cli, ...args]);
  const run = spawnSync(cli, args, {cwd: root, env, encoding: 'utf8', windowsHide: true, timeout: 300000});
  const resultFile = path.join(dir, 'path.json');
  const result = fs.existsSync(resultFile) ? JSON.parse(fs.readFileSync(resultFile, 'utf8')) : null;
  const report = {map: map.id, backend, requested: {start: map.start, goal: map.goal, yaw: 'auto'},
    process_status: run.status, process_error: run.error?.message || null, result};
  fs.writeFileSync(path.join(dir, 'fixed_result.json'), JSON.stringify(report, null, 2) + '\n');
  fs.writeFileSync(path.join(dir, 'fixed.log'), (run.stdout || '') + '\n' + (run.stderr || ''));
  assert(!run.error && [0,3].includes(run.status), '固定路线进程未正常结束，请检查：'+dir);
  assert(result && typeof result.success === 'boolean', '固定路线缺少有效输出：'+dir);
  assert.equal(result.success, run.status === 0, '退出状态与规划结果不一致：'+dir);
  return report;
}
function readJson(file) {
  return fs.existsSync(file) ? JSON.parse(fs.readFileSync(file, 'utf8')) : null;
}
function elapsedMs(file) {
  const log = fs.existsSync(file) ? fs.readFileSync(file, 'utf8') : '';
  return Number(/总耗时 (\d+) ms/.exec(log)?.[1]) || null;
}
function summarize() {
  const custom = [];
  const native = [];
  for (const map of maps) for (const backend of backends) {
    const dir = path.join(output, `${map.id}_${backend}`);
    const meta = readJson(path.join(dir, 'meta.json'));
    const route = readJson(path.join(dir, 'path.json'));
    const check = readJson(path.join(dir, 'navigation_check.json'));
    if (meta) custom.push({map: map.id, backend, parameters: meta.backend_parameters,
      elapsed_ms: elapsedMs(path.join(dir, 'navigation.log')), input_points: {raw: meta.filtered_points + meta.rejected_points,
        filtered: meta.filtered_points, rejected: meta.rejected_points}, classification: {ground: meta.ground_points,
        non_ground: meta.obstacle_points, model_points: meta.model_points, observed_cells: meta.terrain_observed_cells},
      costmap: {rows: meta.rows, cols: meta.cols, resolution: meta.resolution, vehicle_height: meta.vehicle_height,
        headroom: meta.headroom, completion_cells: meta.ground_completion_cells}, auto_route: check || route});
  }
  for (const map of maps) for (const backend of ['grid_map', 'csf']) {
    const dir = path.join(output, `${map.id}_native_${backend}`);
    const meta = readJson(path.join(dir, 'native_meta.json'));
    const check = readJson(path.join(dir, 'check.json'));
    if (meta) native.push({map: map.id, backend, revision: meta.backend_revision, parameters: meta.parameters,
      counts: meta.counts, stages: meta.stages, verified: check ? {native_data_unchanged: check.native_data_unchanged,
        costmap_view_rejected: check.costmap_view_rejected, frame_hashes: check.frameHashes} : null});
  }
  const fixed = readJson(path.join(output, 'fixed_routes.json')) || [];
  assert.equal(custom.length, 6, '缺少定制后端结果，不能报告全流程完成');
  assert.equal(native.length, 4, '缺少原生后端结果，不能报告全流程完成');
  assert.equal(fixed.length, 6, '缺少固定端点结果，不能报告全流程完成');
  for (const item of custom) {
    assert.equal(item.classification.ground+item.classification.non_ground,item.input_points.filtered,'分类点数不守恒');
    assert(item.auto_route.success && !item.auto_route.fallback,'自动演示不是成功的车辆曲率路径');
  }
  for (const item of native) assert(item.verified?.native_data_unchanged && item.verified.costmap_view_rejected,'原生结果缺少核查证据');
  for (const item of fixed) assert(!item.process_error && [0,3].includes(item.process_status) && item.result &&
    item.result.success === (item.process_status===0),'固定路线记录不是有效运行结果');
  fs.writeFileSync(path.join(output, 'pipeline_summary.json'), JSON.stringify({
    scope: '两张完整真实 PCD；ROI 仅用于相机；自动目标仅验证各后端可运行，固定端点才可横向比较。',
    maps: maps.map(({id, pcd, focus, start, goal}) => ({id, pcd, focus, fixed_request: {start, goal, yaw: 'auto'}})),
    custom, native, fixed_routes: fixed,
  }, null, 2) + '\n');
}

const fixed = [];
if (!fixedOnly && !summaryOnly) {
  for (const map of maps) {
    for (const backend of backends) {
      const dir = path.join(output, `${map.id}_${backend}`);
      runNode('native_nav/tests/check_navigation.js', [map.pcd, dir, backend]);
      runNode('native_nav/tests/capture_roi_stages.js', [path.join(dir, 'roi'), map.pcd, backend, map.focus]);
    }
    for (const backend of ['grid_map', 'csf']) {
      runNode('native_nav/tests/check_native_output.js', [map.pcd, backend,
        path.join(output, `${map.id}_native_${backend}`), map.focus]);
    }
  }
}
if (!summaryOnly) {
  for (const map of maps) for (const backend of backends) fixed.push(runFixed(map, backend));
  fs.writeFileSync(path.join(output, 'pipeline_commands.json'), JSON.stringify(commandLog, null, 2) + '\n');
  fs.writeFileSync(path.join(output, 'fixed_routes.json'), JSON.stringify(fixed, null, 2) + '\n');
}
summarize();
console.log(summaryOnly ? '结果摘要已更新：' + output : '全流程复现完成：' + output);
