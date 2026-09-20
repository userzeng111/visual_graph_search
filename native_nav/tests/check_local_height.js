// 真实地图高程修正：拟合基准不变，不抬高地面吞低障，不超出拟合证据带。
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const [beforeDir, afterDir] = process.argv.slice(2);
if (!beforeDir || !afterDir) throw new Error('参数：node check_local_height.js 修复前目录 修复后目录');
const read = (dir, name) => fs.readFileSync(path.join(dir, name));
const before = JSON.parse(read(beforeDir, 'meta.json'));
const after = JSON.parse(read(afterDir, 'meta.json'));
for (const key of ['rows', 'cols', 'resolution', 'origin_x', 'origin_y',
  'filtered_points', 'rejected_points', 'ground_classification_threshold']) {
  assert.deepEqual(after[key], before[key], `局部高程修正不得改变输入或分类容差：${key}`);
}
for (let i = 0; i < before.patches.length; ++i) {
  for (const key of ['x', 'y', 'valid', 'a', 'b', 'c', 'rms', 'inliers']) {
    assert.equal(after.patches[i][key], before.patches[i][key], `拟合基准被修改：${i}/${key}`);
  }
  const grid = after.patches[i].residual_grid;
  if (grid) {
    assert.equal(grid.offsets.length, grid.cols * grid.rows, '局部高程网格长度错误');
    assert(grid.offsets.every(v => v === null || (v <= 0 && v >= -after.ground_inlier_threshold - 1e-7)),
      '局部高程网格存在超出证据范围的修正');
  }
}
const patchX = Math.min(...after.patches.map(p => p.x));
const patchY = Math.min(...after.patches.map(p => p.y));
const patchSize = after.ground_voxel;
const patches = new Map(after.patches.map(p => [
  `${Math.round((p.x-patchX)/patchSize)},${Math.round((p.y-patchY)/patchSize)}`, p]));
const layers = read(afterDir, 'layer_mask.raw');
const occupied = read(afterDir, 'occupied.raw');
const lethal = read(afterDir, 'lethal.raw');
let corrected = 0, addedSupport = 0, lostSupport = 0, minDelta = 0;
for (let i = 0; i < layers.length; ++i) {
  const oldZ = before.ground_z[i], newZ = after.ground_z[i];
  if (oldZ !== null && newZ !== null) {
    const delta = newZ - oldZ;
    assert(delta <= 1e-7, '局部修正抬高了已有地面');
    assert(delta >= -after.ground_inlier_threshold - 1e-7, '局部修正超出拟合证据带');
    if (delta < -1e-7) ++corrected;
    minDelta = Math.min(minDelta, delta);
  } else if (oldZ === null && newZ !== null) ++addedSupport;
  else if (oldZ !== null && newZ === null) ++lostSupport;
  assert(newZ !== null || lethal[i], '无实际地面支撑格被放行');
  if (newZ !== null) {
    const x = after.origin_x + (i % after.cols + .5) * after.resolution;
    const y = after.origin_y + (Math.floor(i / after.cols) + .5) * after.resolution;
    const p = patches.get(`${Math.floor((x-patchX)/patchSize)},${Math.floor((y-patchY)/patchSize)}`);
    assert(p && p.valid, '地面高程缺少有效局部基准');
    const grid = p.residual_grid;
    let delta = 0;
    if (grid) {
      const c = Math.max(0, Math.min(grid.cols-1, Math.floor((x-p.x)/grid.resolution)));
      const r = Math.max(0, Math.min(grid.rows-1, Math.floor((y-p.y)/grid.resolution)));
      delta = grid.offsets[r*grid.cols+c] ?? 0;
    }
    assert(Math.abs(newZ - (p.a*x+p.b*y+p.c+delta)) < 1e-6,
      '代价地面高程与导出的局部高度模型不一致');
  }
  assert(!occupied[i] || !(layers[i] & 32), '已占据实体混入未知空间');
  assert(!(layers[i] & 2) || lethal[i], '车体障碍未阻挡规划');
}
assert(corrected > 0, '真实地图未采用任何局部高程修正');
assert(after.unclassified_layer_points < before.unclassified_layer_points, '实际待定点数量没有减少');
console.log(JSON.stringify({ corrected_cells: corrected, min_height_delta: minDelta,
  added_supported_cells: addedSupport, lost_supported_cells: lostSupport,
  pending_points_before: before.unclassified_layer_points,
  pending_points_after: after.unclassified_layer_points,
  pending_cells_before: before.pending_cells, pending_cells_after: after.pending_cells,
  low_points_before: before.low_layer_points, low_points_after: after.low_layer_points,
  body_points_before: before.body_layer_points, body_points_after: after.body_layer_points,
  plane_coefficients_unchanged: true }, null, 2));
