// 真实地图恢复地面验证：保留原有效局部面，仅从真实点增加经过验证的支撑。
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const [beforeDir, afterDir] = process.argv.slice(2);
if (!beforeDir || !afterDir) throw new Error('参数：node check_ground_recovery.js 修复前目录 修复后目录');
const read = (dir, name) => fs.readFileSync(path.join(dir, name));
const before = JSON.parse(read(beforeDir, 'meta.json'));
const after = JSON.parse(read(afterDir, 'meta.json'));
for (const key of ['rows', 'cols', 'resolution', 'origin_x', 'origin_y',
  'filtered_points', 'rejected_points']) {
  assert.deepEqual(after[key], before[key], `地面恢复不得改变过滤输入：${key}`);
}
let recovered = 0, addedSupport = 0;
for (let i = 0; i < before.patches.length; ++i) {
  const old = before.patches[i], current = after.patches[i];
  assert.equal(current.x, old.x); assert.equal(current.y, old.y);
  if (old.valid) {
    for (const key of ['valid', 'a', 'b', 'c', 'rms', 'inliers']) {
      assert.equal(current[key], old[key], `原有效局部面被修改：${i}/${key}`);
    }
  } else if (current.valid) {
    assert(current.recovered, '新恢复面缺少诊断标记');
    ++recovered;
  }
}
const layers = read(afterDir, 'layer_mask.raw');
const occupied = read(afterDir, 'occupied.raw');
const lethal = read(afterDir, 'lethal.raw');
for (let i = 0; i < layers.length; ++i) {
  if (before.ground_z[i] !== null) {
    assert.equal(after.ground_z[i], before.ground_z[i], '原有承载地面被移除或改变');
  } else if (after.ground_z[i] !== null) ++addedSupport;
  assert(after.ground_z[i] !== null || lethal[i], '无地面支撑格被错误放行');
  assert(!occupied[i] || !(layers[i] & 32), '占据实体混入未知空间');
  assert(!(layers[i] & 2) || lethal[i], '车体障碍未阻挡规划');
}
assert(recovered > 0, '真实地图未恢复任何失败局部面');
assert.equal(after.recovered_ground_patches, recovered, '恢复块统计与实际面不一致');
assert(after.pending_cells < before.pending_cells, '真实地图待定实体没有减少');
console.log(JSON.stringify({ recovered_patches: recovered, added_supported_cells: addedSupport,
  pending_before: before.pending_cells, pending_after: after.pending_cells,
  ground_points_before: before.ground_points, ground_points_after: after.ground_points,
  body_points_before: before.body_layer_points, body_points_after: after.body_layer_points,
  original_planes_unchanged: true, original_support_unchanged: true }, null, 2));
