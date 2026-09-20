// 对比同一真实地图修复前后：高度参考可以扩展，承载地面不能被补造。
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const [beforeDir, afterDir] = process.argv.slice(2);
if (!beforeDir || !afterDir) throw new Error('参数：node check_wall_reference.js 修复前目录 修复后目录');
const read = (dir, name) => fs.readFileSync(path.join(dir, name));
const before = JSON.parse(read(beforeDir, 'meta.json'));
const after = JSON.parse(read(afterDir, 'meta.json'));
for (const key of ['rows', 'cols', 'resolution', 'origin_x', 'origin_y',
  'ground_points', 'filtered_points', 'rejected_points', 'ground_z']) {
  assert.deepEqual(after[key], before[key], `障碍参考修复不得改变地面支撑或输入：${key}`);
}
const oldLayers = read(beforeDir, 'layer_mask.raw');
const layers = read(afterDir, 'layer_mask.raw');
const occupied = read(afterDir, 'occupied.raw');
const lethal = read(afterDir, 'lethal.raw');
let recoveredBody = 0, recoveredHigh = 0, bodyAndHigh = 0;
for (let i = 0; i < layers.length; ++i) {
  if ((oldLayers[i] & 128) && !(layers[i] & 128)) {
    if (layers[i] & 2) ++recoveredBody;
    if (layers[i] & 8) ++recoveredHigh;
  }
  if ((layers[i] & 2) && (layers[i] & 8)) ++bodyAndHigh;
  assert(!occupied[i] || !(layers[i] & 32), '已占据格混入未知空间');
  assert(!(layers[i] & 2) || lethal[i], '车体障碍未阻挡规划');
  assert(after.ground_z[i] !== null || lethal[i], '扩展参考错误放行无承载地面格');
}
assert(recoveredBody > 0, '真实地图没有任何待定格恢复车体障碍分类');
assert(after.pending_cells < before.pending_cells, '真实地图待定格没有减少');
console.log(JSON.stringify({
  before_pending_cells: before.pending_cells, after_pending_cells: after.pending_cells,
  before_body_points: before.body_layer_points, after_body_points: after.body_layer_points,
  recovered_body_cells: recoveredBody, recovered_high_cells: recoveredHigh,
  body_and_high_cells: bodyAndHigh, support_unchanged: true,
}, null, 2));
