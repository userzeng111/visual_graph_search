// 用真实地图核对区域生长模型、导出高度与规划掩码；数量变化只作诊断，不代替地面语义验收。
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const [beforeDir, afterDir] = process.argv.slice(2);
if (!beforeDir || !afterDir) throw new Error('参数：node check_region_ground.js 修复前目录 修复后目录');
const read = (dir, name) => fs.readFileSync(path.join(dir, name));
const before = JSON.parse(read(beforeDir, 'meta.json'));
const after = JSON.parse(read(afterDir, 'meta.json'));
for (const key of ['rows', 'cols', 'resolution', 'origin_x', 'origin_y',
  'filtered_points', 'rejected_points', 'ground_classification_threshold']) {
  assert.deepEqual(after[key], before[key], `输入或分类容差变化：${key}`);
}
const size = after.rows * after.cols;
for (const key of ['ground_z', 'reference_ground_z', 'ceiling_z', 'ground_patch', 'ground_surface']) {
  assert.equal(after[key].length, size, `高度数组长度错误：${key}`);
}
const layers = read(afterDir, 'layer_mask.raw');
const occupied = read(afterDir, 'occupied.raw');
const lethal = read(afterDir, 'lethal.raw');
for (const data of [layers, occupied, lethal]) assert.equal(data.length, size, '栅格数据长度错误');
let surfaces = 0;
for (const p of after.patches) {
  const grid = p.local_surface_grid;
  if (!grid) continue;
  assert(grid.resolution > 0 && grid.cols > 0 && grid.rows > 0, '局部面网格尺寸错误');
  assert.equal(grid.cells.length, grid.cols * grid.rows, '局部面数组长度错误');
  for (const cell of grid.cells) {
    if (cell === null) continue;
    assert([cell.a, cell.b, cell.c, cell.rms, cell.support].every(Number.isFinite), '局部面包含非法系数');
    assert(cell.rms >= 0 && cell.support >= 3, '局部面缺少基本拟合证据');
    ++surfaces;
  }
}
assert(surfaces > 0, '没有导出任何区域生长局部面');
assert.equal(after.local_surface_cells, surfaces, '局部面统计不一致');
let raised = 0, lowered = 0, added = 0, lost = 0, modeled = 0;
let minDelta = 0, maxDelta = 0;
for (let i = 0; i < size; ++i) {
  const oldZ = before.ground_z[i], z = after.ground_z[i];
  if (oldZ !== null && z !== null) {
    const delta = z-oldZ;
    if (delta > 1e-6) ++raised;
    if (delta < -1e-6) ++lowered;
    minDelta = Math.min(minDelta, delta);
    maxDelta = Math.max(maxDelta, delta);
  } else if (oldZ === null && z !== null) ++added;
  else if (oldZ !== null && z === null) ++lost;
  assert(z !== null || lethal[i], '无实际地面支撑格被放行');
  assert(!occupied[i] || !(layers[i] & 32), '已占据实体混入未知空间');
  assert(!(layers[i] & 2) || lethal[i], '车体障碍未阻挡规划');
  assert(!(layers[i] & 128) || lethal[i], '待定实体未阻挡规划');
  if (z === null) {
    assert.equal(after.ground_patch[i], -1, '未知格不应引用地面来源');
    assert.equal(after.ground_surface[i], -1, '未知格不应引用局部面');
    continue;
  }
  const x = after.origin_x + (i % after.cols + .5) * after.resolution;
  const y = after.origin_y + (Math.floor(i/after.cols) + .5) * after.resolution;
  const source = after.ground_patch[i];
  assert(Number.isInteger(source) && source >= 0 && source < after.patches.length, '地面来源索引越界');
  const patch = after.patches[source];
  assert(patch.valid, '地面高程缺少有效来源块');
  let plane = patch;
  let box = {x:patch.x, y:patch.y, w:patch.size, h:patch.size};
  const local = after.ground_surface[i];
  assert(Number.isInteger(local) && local >= -1, '局部面来源索引非法');
  if (local >= 0) {
    const grid = patch.local_surface_grid;
    assert(grid && local < grid.cells.length && grid.cells[local], '地面来源局部面不存在');
    plane = grid.cells[local];
    const c = local % grid.cols, r = Math.floor(local/grid.cols);
    box = {x:patch.x+c*grid.resolution, y:patch.y+r*grid.resolution,
      w:Math.min(grid.resolution,patch.size-c*grid.resolution),
      h:Math.min(grid.resolution,patch.size-r*grid.resolution)};
    ++modeled;
  }
  const dx = Math.max(box.x-x, 0, x-(box.x+box.w));
  const dy = Math.max(box.y-y, 0, y-(box.y+box.h));
  assert(Math.hypot(dx,dy) <= after.ground_support_radius + 1e-6, '可通行高度外推超过地面支撑半径');
  assert(Math.abs(z-(plane.a*x+plane.b*y+plane.c)) < 1e-6, '代价高度与导出的局部面不一致');
}
let pointTransitions;
if (process.argv.includes('--point-diff')) {
  const rows = (dir, name) => read(dir, name).toString('utf8').trim().split(/\r?\n/).filter(Boolean);
  const names = {ground:'stage_ground.xyz', low:'layer_low.xyz', body:'layer_body.xyz',
    high:'layer_high.xyz', pending:'layer_unclassified.xyz'};
  const counts = {ground:'ground_points', low:'low_layer_points', body:'body_layer_points',
    high:'high_layer_points', pending:'unclassified_layer_points'};
  const oldLabels = new Map();
  for (const [label, file] of Object.entries(names)) {
    const data = rows(beforeDir, file);
    assert.equal(data.length, before[counts[label]], '逐点对比要求未采样的小范围数据');
    for (const xyz of data) oldLabels.set(xyz, label);
  }
  pointTransitions = {};
  for (const [label, file] of Object.entries(names)) {
    const data = rows(afterDir, file);
    assert.equal(data.length, after[counts[label]], '逐点对比要求未采样的小范围数据');
    for (const xyz of data) {
      const source = oldLabels.get(xyz) ?? '未列入旧分类';
      const key = `${source}->${label}`;
      pointTransitions[key] = (pointTransitions[key] ?? 0) + 1;
    }
  }
}
console.log(JSON.stringify({local_surfaces:surfaces, modeled_ground_cells:modeled,
  raised_cells:raised, lowered_cells:lowered, min_delta:minDelta, max_delta:maxDelta,
  added_support:added, lost_support:lost,
  before:{ground:before.ground_points,low:before.low_layer_points,body:before.body_layer_points,
    high:before.high_layer_points,pending:before.unclassified_layer_points,pending_cells:before.pending_cells},
  after:{ground:after.ground_points,low:after.low_layer_points,body:after.body_layer_points,
    high:after.high_layer_points,pending:after.unclassified_layer_points,pending_cells:after.pending_cells},
  point_transitions:pointTransitions},null,2));
