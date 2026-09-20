// 比较同一真实地图开启/关闭补全的导出，防止补孔改掉实体或原有地面。
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { createHash } = require('node:crypto');
const [beforeDir, afterDir] = process.argv.slice(2);
assert(beforeDir && afterDir, '参数：node check_ground_completion.js 补全关闭目录 补全开启目录');
const json = (dir, name) => JSON.parse(fs.readFileSync(path.join(dir, name), 'utf8'));
const before = json(beforeDir, 'meta.json'), after = json(afterDir, 'meta.json');
for (const field of ['rows', 'cols', 'resolution', 'origin_x', 'origin_y', 'voxel_size', 'ground_points', 'obstacle_points']) {
  assert.equal(after[field], before[field], `补孔不应改变 ${field}`);
}
const n = before.rows * before.cols;
const names = ['region', 'base_region', 'lethal', 'inflated', 'layer_mask', 'occupied', 'unclassified', 'ceiling_known'];
const old = {}, current = {};
for (const name of names) {
  old[name] = fs.readFileSync(path.join(beforeDir, name + '.raw'));
  current[name] = fs.readFileSync(path.join(afterDir, name + '.raw'));
  assert.equal(old[name].length, n); assert.equal(current[name].length, n);
}
const records = json(afterDir, 'ground_completion.json');
const kinds = fs.readFileSync(path.join(afterDir, 'completion_kind.raw'));
assert.equal(kinds.length, n);
const changed = new Set(records.map(record => record.index));
assert.equal(changed.size, records.length, '补全记录不得重复');
for (let i = 0; i < n; i++) {
  if (!changed.has(i)) {
    for (const name of names) assert.equal(current[name][i], old[name][i], `未补全格 ${i} 的 ${name} 被改变`);
    for (const name of ['ground_z', 'reference_ground_z', 'ceiling_z', 'cost', 'ground_patch', 'ground_surface']) {
      assert.equal(after[name][i], before[name][i], `原有格 ${i} 的 ${name} 被改变`);
    }
    assert.equal(kinds[i], 0);
  } else {
    assert.equal(before.ground_z[i], null, '不得覆盖原有地面高程');
    assert.equal(before.ceiling_z[i], null, '不得覆盖已有顶部');
    assert.equal(old.layer_mask[i], 32, '仅允许处理纯未知空格');
    assert.equal(old.occupied[i], 0, '不得移除真实实体');
    assert.equal(old.unclassified[i], 0, '不得放行待定实体');
    assert.equal(current.region[i], 0); assert.equal(current.lethal[i], 0);
    assert.equal(current.layer_mask[i], 1);
    assert.equal(current.occupied[i], 0); assert.equal(current.unclassified[i], 0);
    assert(Number.isFinite(after.ground_z[i]));
    assert([3, 4].includes(current.ceiling_known[i]), '补全净空必须保留推断标记');
  }
}
for (const record of records) {
  const i = record.index;
  assert([1, 2].includes(record.kind) && kinds[i] === record.kind);
  assert(record.clearance_inferred && record.original_ground_z === null && record.original_ceiling_z === null);
  assert(record.source_cells.length > 0 && record.source_cells.every(j =>
    Number.isInteger(j) && j >= 0 && j < n && !changed.has(j) &&
    Number.isFinite(before.ground_z[j]) && !old.lethal[j] && !old.occupied[j]),
  '补全必须以未修改的可靠地面为来源，禁止循环传播');
  if (record.kind === 1) {
    assert(record.observed_point?.length === 3 && record.observed_point.every(Number.isFinite), '真实恢复必须保留真实点');
    assert(record.max_support_distance <= before.ground_support_radius + 1e-6, '真实点支撑不得越过半径');
  } else {
    assert.equal(after.ground_patch[i], -1, '推断格不能伪造观测粗面来源');
    assert.equal(after.ground_surface[i], -1, '推断格不能伪造观测细面来源');
  }
}
// 真正的实体点云层必须逐字节不变，而不只是统计量相等。
for (const name of ['stage_filtered.xyz', 'layer_low.xyz', 'layer_body.xyz', 'layer_high.xyz', 'layer_unclassified.xyz']) {
  const hash = dir => createHash('sha256').update(fs.readFileSync(path.join(dir, name))).digest('hex');
  assert.equal(hash(afterDir), hash(beforeDir), `补孔改变了 ${name}`);
}
const summary = { success: true, completed: records.length,
  recovered: records.filter(record => record.kind === 1).length,
  inferred: records.filter(record => record.kind === 2).length,
  original_cells_unchanged: n - records.length,
  occupied_layers_unchanged: true, before: path.resolve(beforeDir), after: path.resolve(afterDir) };
fs.writeFileSync(path.join(afterDir, 'ground_completion_check.json'), JSON.stringify(summary, null, 2));
console.log('真实地图补全对照验证通过：' + JSON.stringify(summary));
