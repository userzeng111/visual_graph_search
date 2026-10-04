// 一次真实 garden 建图，复核用户五点、错误命令及同会话重复规划，不重写地图。
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { spawn } = require('node:child_process');
const { createHash } = require('node:crypto');
const [pcd, directory, ...buildArgs] = process.argv.slice(2);
if (!pcd || !directory) throw new Error('参数：node check_session.js lio_garden_GlobalMap.pcd 输出目录 [建图CLI参数...]');
const output = path.resolve(directory);
fs.mkdirSync(output, { recursive: true });
const cli = process.env.PCDNAV_CLI
  ? path.resolve(process.env.PCDNAV_CLI)
  : path.resolve(__dirname, '../build/bin/Release/pcdnav_cli.exe');
const pcl = process.env.PCDNAV_PCL_ROOT || 'D:/DevTools/PCL 1.12.1';
const env = { ...process.env };
const pathKeys = Object.keys(env).filter(key => key.toLowerCase() === 'path');
const inherited = pathKeys.map(key => env[key]).filter(Boolean).join(path.delimiter);
pathKeys.forEach(key => delete env[key]);
env.PATH = [pcl + '/bin', pcl + '/3rdParty/VTK/bin', pcl + '/3rdParty/Boost/bin',
  pcl + '/3rdParty/OpenNI2/Redist', inherited].join(path.delimiter);
const child = spawn(cli, [
  '--pcd', path.resolve(pcd), ...buildArgs, '--auto-goals', '--embedded-view', '--export-dir', output,
], { env, windowsHide: true });
let log = '', buffer = '', frameCount = 0, ready = false, navReady = false;
let resolveReady, rejectReady, rejectRequest, resolveFrame;
const pending = new Map();
const firstFrame = new Promise((resolve, reject) => { resolveReady = resolve; rejectReady = reject; });
const closed = new Promise(resolve => child.on('close', resolve));
const timer = setTimeout(() => {
  const error = new Error('真实地图持久会话验证超时');
  rejectReady(error); if (rejectRequest) rejectRequest(error); child.kill();
}, 240000);
child.on('error', error => { rejectReady(error); if (rejectRequest) rejectRequest(error); });
child.on('close', code => {
  const error = new Error('原生会话提前退出：' + code);
  rejectReady(error); if (rejectRequest) rejectRequest(error);
});
child.stderr.on('data', bytes => { log += bytes; });
child.stdout.setEncoding('utf8');
child.stdout.on('data', chunk => {
  log += chunk; buffer += chunk;
  let end;
  while ((end = buffer.indexOf('\n')) >= 0) {
    const line = buffer.slice(0, end).trim(); buffer = buffer.slice(end + 1);
    if (line === '@@NAV_READY 1') navReady = true;
    if (line === '@@VTK_READY') ready = true;
    if (line.startsWith('@@VTK_FRAME ')) {
      frameCount++;
      if (ready && navReady) resolveReady();
      if (resolveFrame) { resolveFrame(); resolveFrame = null; rejectRequest = null; }
    }
    const match = /^@@NAV_RESULT (\d+) (.+)$/.exec(line);
    if (match) {
      const complete = pending.get(match[1]);
      if (complete) {
        pending.delete(match[1]); rejectRequest = null;
        try { complete.resolve(JSON.parse(match[2])); } catch (error) { complete.reject(error); }
      }
    }
  }
});
function request(line, id) {
  return new Promise((resolve, reject) => {
    pending.set(String(id), { resolve, reject }); rejectRequest = reject;
    child.stdin.write(line + '\n');
  });
}
function command(kind, id, points) {
  return `${kind} ${id} 2 1 0.2 4 hybrid 0 1 ${points.length} ` +
    points.map(p => `${p.x} ${p.y} ${Number.isFinite(p.yaw) ? p.yaw : 'auto'}`).join(' ');
}
function view(line) {
  return new Promise((resolve, reject) => {
    resolveFrame = resolve; rejectRequest = reject; child.stdin.write(line + '\n');
  });
}
async function focusRoute(points) {
  const xs = points.map(p => p.x), ys = points.map(p => p.y);
  const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
  await view('view top 255 24 1280 820');
  const height = Math.max(maxY - minY + 12, (maxX - minX + 12) * 820 / 1280);
  await view(`focus ${(minX + maxX) / 2} ${(minY + maxY) / 2} ${height}`);
}
const hash = file => createHash('sha256').update(fs.readFileSync(path.join(output, file))).digest('hex');
async function run() {
  await firstFrame;
  const baselinePlan = JSON.parse(fs.readFileSync(path.join(output, 'path.json')));
  assert(baselinePlan.success && baselinePlan.points.length >= 2, '真实地图自动车辆端点应可规划');
  const immutable = ['meta.json', 'region.raw', 'layer_mask.raw', 'lethal.raw', 'inflated.raw', 'ceiling_known.raw', 'non_low_ceiling_known.raw', 'completion_kind.raw', 'ground_completion.json'];
  const baseline = Object.fromEntries(immutable.map(file => [file, { hash: hash(file), mtime: fs.statSync(path.join(output, file)).mtimeMs }]));
  const meta = JSON.parse(fs.readFileSync(path.join(output, 'meta.json')));
  const nonLowCeilings = fs.readFileSync(path.join(output, 'non_low_ceiling_known.raw'));
  assert.equal(nonLowCeilings.length, meta.rows * meta.cols, '条件通行净空状态尺寸错误');
  assert.equal(meta.non_low_ceiling_z.length, nonLowCeilings.length);
  nonLowCeilings.forEach((state, index) => {
    assert(state <= 4, '条件通行净空来源状态越界');
    assert.equal(meta.non_low_ceiling_z[index] !== null, state === 2 || state === 4,
      '条件通行净空高度与来源掩码不一致');
  });
  const ceilings = fs.readFileSync(path.join(output, 'ceiling_known.raw'));
  assert.equal(ceilings.length, meta.rows * meta.cols, '净空状态掩码大小错误');
  const ceilingCounts = [0, 0, 0, 0, 0];
  ceilings.forEach((value, index) => {
    assert(value <= 4, '净空状态或来源超出范围'); ceilingCounts[value]++;
    assert.equal(meta.ceiling_z[index] !== null, value === 2 || value === 4, '有限净空与状态掩码不一致');
  });
  assert(ceilingCounts.slice(0, 3).every(Boolean), '真实地图应保留原未知、开放与有限顶面三种净空状态');
  const completionKinds = fs.readFileSync(path.join(output, 'completion_kind.raw'));
  const completions = JSON.parse(fs.readFileSync(path.join(output, 'ground_completion.json')));
  const occupied = fs.readFileSync(path.join(output, 'occupied.raw'));
  const cells = new Set();
  assert.equal(completionKinds.length, ceilings.length);
  assert.equal(meta.ground_completion_cells, completions.length);
  for (const record of completions) {
    assert(Number.isInteger(record.index) && record.index >= 0 && record.index < ceilings.length && !cells.has(record.index));
    cells.add(record.index);
    assert(record.kind === 1 || record.kind === 2); assert.equal(completionKinds[record.index], record.kind);
    assert.equal(record.original_ground_z, null); assert.equal(record.original_ceiling_z, null);
    assert(Number.isFinite(meta.ground_z[record.index]) && Number.isFinite(record.ground_z));
    assert.equal(occupied[record.index], 0, '补全不能吞掉实体占据');
    assert.equal(record.clearance_inferred, true);
    assert(ceilings[record.index] === 3 || ceilings[record.index] === 4, '补全净空不得冒充原始观测');
    assert(record.source_cells.length && record.source_cells.every(i =>
      Number.isInteger(i) && i >= 0 && i < ceilings.length && completionKinds[i] === 0 && meta.ground_z[i] !== null), '补全不能递归使用新补格作证据');
    if (record.kind === 1) assert(record.observed_point?.length === 3 && record.observed_point.every(Number.isFinite));
    else assert.equal(record.observed_point, null);
  }
  assert.equal(completionKinds.filter(Boolean).length, completions.length);
  const points = [
    { x: 77.85074159221878, y: -5.446313140108089 },
    { x: 73.28703253543293, y: -0.41529691111753664 },
    { x: 67.14963070044503, y: -1.5158317112092163 },
    { x: 26.70572630065317, y: -32.488025370932206 },
    { x: 14.588291908497624, y: -24.46984325597853 },
  ];
  const checks = await request(command('check', 1, points), 1);
  assert.equal(checks.ok, true); assert.equal(checks.checks.length, points.length);
  assert.equal(checks.checks[2].valid, true, '用户第3点仍被未指定航向的预检误拒绝');
  assert.equal(checks.checks[2].explicit_yaw, false);
  assert(Math.hypot(checks.checks[2].accepted.x - points[2].x,
    checks.checks[2].accepted.y - points[2].y) <= 2, '吸附超出2米');
  assert.equal(frameCount, 1, '仅预检不应重建VTK场景');
  for (const [id, text] of [
    [2, 'check 2 nan 1 .2 4 hybrid 0 1 1 0 0 auto'],
    [3, 'check 3 2 1 .2 4 hybrid 0 1 257'],
    [4, 'plan 4 2 1 .2 4 hybrid 0 1 1 0 0 auto'],
    [5, command('check', 5, [points[0]]) + ' 多余参数'],
    [6, 'check 6 2 1 .2 4 hybrid 0 1 1 0 0 nan'],
    [0, 'check 9007199254740992 2 1 .2 4 hybrid 0 1 1 0 0 auto'],
  ]) {
    const error = await request(text, id);
    assert.equal(error.ok, false, '非法命令未明确拒绝'); assert(error.message);
  }
  const single = await request(command('check', 7, [points[0]]), 7);
  assert.equal(single.ok, true, '错误命令之后会话未恢复'); assert.equal(single.checks.length, 1);
  assert.equal(typeof single.checks[0].low_obstacle_required, 'boolean', '预检未说明低障条件');
  await focusRoute(points);
  const beforePlanFrame = frameCount;
  const full = await request(command('plan', 8, points), 8);
  assert.equal(full.ok, true); assert.equal(full.checks.length, points.length);
  for (const field of ['low_obstacle_used', 'low_obstacle_relaxed']) {
    assert.equal(typeof full[field], 'boolean', '会话规划缺少低障状态：' + field);
  }
  assert.equal(typeof full.preference_message, 'string', '会话规划缺少优先避让说明');
  assert(full.checks[2].valid, '实际规划与预检第3点结果不一致');
  assert(Number.isFinite(full.elapsed_ms));
  assert.equal(frameCount, beforePlanFrame + 1, '规划结果必须在刷新帧之后应答');
  assert.deepEqual(JSON.parse(fs.readFileSync(path.join(output, 'path.json'))).checks, full.checks);
  fs.writeFileSync(path.join(output, 'user_route.json'), JSON.stringify(full, null, 2));
  fs.copyFileSync(path.join(output, 'vtk_frame.png'), path.join(output, 'user_route.png'));
  const repeat = await request(command('plan', 9, baselinePlan.waypoints), 9);
  assert.equal(repeat.ok, true); assert(repeat.success && !repeat.fallback, repeat.message);
  assert(repeat.points.length >= 2); assert.equal(frameCount, beforePlanFrame + 2);
  const pathFile = path.join(output, 'path.json');
  const savedFile = path.join(output, 'path.saved.json');
  fs.renameSync(pathFile, savedFile); fs.mkdirSync(pathFile);
  try {
    const writeError = await request(command('plan', 10, baselinePlan.waypoints), 10);
    assert.equal(writeError.ok, false, '写出路径失败不得报告成功');
    assert.match(writeError.message, /路径导出失败/);
    assert.equal(frameCount, beforePlanFrame + 2, '导出失败不得替换原路径画面');
  } finally { fs.rmdirSync(pathFile); fs.renameSync(savedFile, pathFile); }
  for (const file of immutable) {
    assert.equal(hash(file), baseline[file].hash, '会话规划污染地图：' + file);
    assert.equal(fs.statSync(path.join(output, file)).mtimeMs, baseline[file].mtime, '会话规划重写地图：' + file);
  }
  const summary = { success: true, user_route_success: full.success, user_route_message: full.message,
    user_route_ms: full.elapsed_ms, user_failed_segment: full.failed_segment,
    user_failed_waypoint: full.failed_waypoint, user_checks: full.checks,
    user_low_obstacle_used: full.low_obstacle_used,
    user_low_obstacle_relaxed: full.low_obstacle_relaxed,
    preference_message: full.preference_message,
    repeat_ms: repeat.elapsed_ms, repeat_points: repeat.points.length, ceiling_counts: ceilingCounts,
    ground_completion_cells: completions.length };
  fs.writeFileSync(path.join(output, 'session_check.json'), JSON.stringify(summary, null, 2));
  await focusRoute(repeat.points);
  fs.copyFileSync(path.join(output, 'vtk_frame.png'), path.join(output, 'session_route.png'));
  child.stdin.end('close\n'); assert.equal(await closed, 0);
  assert.equal((log.match(/\[1\] 原始点云/g) || []).length, 1, '会话重复读取了点云');
  console.log('真实地图持久会话通过：' + JSON.stringify({ ...summary, user_checks: undefined }));
}
run().catch(error => { console.error(error); process.exitCode = 1; child.kill(); }).finally(() => {
  clearTimeout(timer); fs.writeFileSync(path.join(output, 'session.log'), log);
});
