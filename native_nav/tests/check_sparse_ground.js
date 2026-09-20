// 用同一真实地图验证零散待定点归一，不允许改写地面模型或丢失其它高度层。
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const [beforeDir, afterDir] = process.argv.slice(2);
if (!beforeDir || !afterDir) throw new Error('参数：node check_sparse_ground.js 修复前目录 修复后目录');
const read = (dir, name) => fs.readFileSync(path.join(dir, name));
const before = JSON.parse(read(beforeDir, 'meta.json'));
const after = JSON.parse(read(afterDir, 'meta.json'));
for (const key of ['rows', 'cols', 'origin_x', 'origin_y', 'resolution', 'filtered_points',
  'ground_z', 'ground_patch', 'ground_surface', 'reference_ground_z', 'ceiling_z',
  'ground_points', 'low_layer_points', 'body_layer_points', 'high_layer_points']) {
  assert.deepEqual(after[key], before[key], `归一不应改变：${key}`);
}
const oldMask = read(beforeDir, 'layer_mask.raw');
const mask = read(afterDir, 'layer_mask.raw');
const oldOccupied = read(beforeDir, 'occupied.raw');
const occupied = read(afterDir, 'occupied.raw');
let restored = 0;
for (let i = 0; i < mask.length; ++i) {
  assert.equal(mask[i] & 126, oldMask[i] & 126, '其它高度层或未知空间发生变化');
  if (mask[i] === oldMask[i]) {
    assert.equal(occupied[i], oldOccupied[i], '未归一格的占据状态改变');
    continue;
  }
  assert(oldMask[i] & 128, '改动了非待定格');
  assert(!(mask[i] & 128) && (mask[i] & 1), '归一格未移除待定或未恢复地面');
  assert(after.ground_z[i] !== null, '归一填充了无支撑区域');
  assert.equal(occupied[i], (mask[i] & 14) ? 1 : 0, '归一误删其它高度实体');
  ++restored;
}
const rows = read(afterDir, 'layer_normalized_ground.xyz').toString('utf8').trim().split(/\r?\n/).filter(Boolean);
const oldNormalizedFile = path.join(beforeDir, 'layer_normalized_ground.xyz');
const oldNormalized = new Set(fs.existsSync(oldNormalizedFile)
  ? fs.readFileSync(oldNormalizedFile, 'utf8').trim().split(/\r?\n/).filter(Boolean) : []);
const removedFile = path.join(afterDir, 'layer_removed_ghost.xyz');
const removed = fs.existsSync(removedFile) ? fs.readFileSync(removedFile, 'utf8').trim().split(/\r?\n/).filter(Boolean) : [];
const removedSet = new Set(removed);
const newRows = rows.filter(row => !oldNormalized.has(row));
const newNormalized = new Set(rows);
for (const row of oldNormalized) assert(newNormalized.has(row), '旧归一点丢失');
if (before.unclassified_layer_points <= 150000) {
  const original = new Set(read(beforeDir, 'layer_unclassified.xyz').toString('utf8').trim().split(/\r?\n/));
  for (const row of [...newRows, ...removed]) assert(original.has(row), '处理点的原始XYZ被改写或并非原待定点');
}
assert.equal(rows.length, after.normalized_ground_points, '归一点导出被采样或漏点');
assert.equal(removed.length, after.removed_ghost_points ?? 0, '残影剔除点导出被采样或漏点');
assert.equal(before.unclassified_layer_points - after.unclassified_layer_points,
  after.normalized_ground_points - (before.normalized_ground_points ?? 0) + removed.length,
  '待定减少数与归一/剔除点不一致');
assert.equal(before.pending_cells - after.pending_cells, restored, '归一格统计错误');
for (const row of [...newRows, ...removed]) {
  const [x, y, z] = row.split(/\s+/).map(Number);
  const col = Math.floor((x-after.origin_x)/after.resolution);
  const r = Math.floor((y-after.origin_y)/after.resolution);
  const i = r*after.cols+col;
  assert(oldMask[i]&128, '归一点原来不是待定实体');
  const p = after.patches[after.ground_patch[i]];
  const sid = after.ground_surface[i];
  const plane = sid < 0 ? p : p.local_surface_grid.cells[sid];
  const residual = z-(plane.a*x+plane.b*y+plane.c);
  const limit = removedSet.has(row) ? .180001 : .120001;
  assert(residual < 0 && residual >= -limit, '处理点不满足有界负向高度差');
}
const result = {normalized_points: after.normalized_ground_points, removed_ghost_points: removed.length, restored_cells: restored,
  pending_before: before.pending_cells, pending_after: after.pending_cells};
fs.writeFileSync(path.join(afterDir, 'sparse_ground_check.json'), JSON.stringify(result, null, 2));
console.log(JSON.stringify(result, null, 2));
