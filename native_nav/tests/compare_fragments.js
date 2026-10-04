'use strict';

// 核对固定真实地图回归产物；大点云XYZ为抽样，完整拒点及地图数组独立核验。
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const crypto = require('node:crypto');
const repo = path.resolve(__dirname, '../..');
const root = path.resolve(process.argv[2] || path.join(repo, 'native_nav/validation/fragment_20261004'));
const masks = ['region', 'base_region', 'lethal', 'inflated', 'layer_mask', 'unclassified',
  'occupied', 'ceiling_known', 'completion_kind', 'non_low_ceiling_known'];
const stages = ['ground', 'obstacles', 'obstacles_before_noise', 'post_noise_rejected', 'fragment_rejected', 'relative'];
const json = file => JSON.parse(fs.readFileSync(file, 'utf8').replace(/^\uFEFF/, ''));
const summary = name => json(path.join(root, name, 'summary.json'));
const key = item => `${item.map}/${item.backend}/${item.ground_classify}`;
const data = (item, file) => fs.readFileSync(path.join(item.export_dir, file));
const lines = buffer => buffer.toString('utf8').trim().split(/\r?\n/).filter(Boolean);
async function hash(file, start = 0) {
  const digest = crypto.createHash('sha256');
  for await (const chunk of fs.createReadStream(file, { start })) digest.update(chunk);
  return digest.digest('hex');
}
function arrayOffset(item) {
  const file = path.join(item.export_dir, 'meta.json'), fd = fs.openSync(file, 'r');
  const prefix = Buffer.alloc(8192);
  try { fs.readSync(fd, prefix, 0, prefix.length, 0); } finally { fs.closeSync(fd); }
  const offset = prefix.indexOf(',"ground_z":[');
  assert(offset >= 0, '缺少地图数组起始位置');
  return [file, offset];
}
async function main() {
  const before = summary('baseline_results'), after = summary('candidate_on');
  assert(before.cases.length > 0 && before.cases.length === after.cases.length, '前后样例数量不一致或为空');
  const indexed = new Map(before.cases.map(item => [key(item), item]));
  const report = { status: 'passed', full_xyz_limit: 150000,
    limitation: '全图XYZ按步长抽样，样本哈希相等不能证明全云逐点相等；完整序列仅在未抽样ROI核对。',
    baseline_cli_sha256: before.cli_sha256, candidate_cli_sha256: after.cli_sha256, cases: [], threads: [] };
  for (const source of before.pcd_maps) {
    assert.equal(after.pcd_maps.find(item => item.id === source.id).sha256, source.sha256);
    assert.equal(await hash(path.join(repo, 'PCD/maps', `lio_${source.id}_GlobalMap.pcd`)), source.sha256.toLowerCase(),
      '原始PCD被修改');
  }
  for (const item of after.cases) {
    const base = indexed.get(key(item)); assert(base, '缺少同参数基线');
    assert.equal(item.ground, base.ground); assert.equal(item.filtered, base.filtered);
    assert.equal(item.non_ground + item.rejected + item.ground, item.filtered, '点数不守恒');
    assert.equal(item.non_ground + item.fragment_rejected, base.non_ground);
    assert.equal(item.rejected, base.rejected + item.fragment_rejected);
    if (base.route?.success) assert(item.route?.success, '原成功路线回归');
    for (const stage of ['ground', 'obstacles_before_noise']) {
      assert.equal(await hash(path.join(base.export_dir, `stage_${stage}.xyz`)),
        await hash(path.join(item.export_dir, `stage_${stage}.xyz`)), '地面或分离输入样本改变');
    }
    const fragment = data(item, 'stage_fragment_rejected.xyz');
    assert.equal(lines(fragment).length, item.fragment_rejected, '小簇拒点导出不完整');
    assert(item.rejected <= report.full_xyz_limit, '拒点已抽样，本比较需要完整拒点产物');
    const oldRejected = data(base, 'stage_post_noise_rejected.xyz'), newRejected = data(item, 'stage_post_noise_rejected.xyz');
    assert(newRejected.subarray(0, oldRejected.length).equals(oldRejected), '半径拒点前缀改变');
    assert(newRejected.subarray(oldRejected.length).equals(fragment), '新增拒点与小簇记录不同');
    const obstacle = lines(data(item, 'stage_obstacles.xyz')), relative = lines(data(item, 'stage_relative.xyz'));
    // 相对云的未知高度为NaN，XYZ导出会跳过；有限样本应保持障碍样本的XY子序列。
    let obstacleIndex = 0;
    for (const line of relative) {
      const xy = line.split(' ').slice(0, 2).join(' ');
      while (obstacleIndex < obstacle.length && obstacle[obstacleIndex].split(' ').slice(0, 2).join(' ') !== xy) ++obstacleIndex;
      assert(obstacleIndex < obstacle.length, '相对高度有限样本不属于障碍XY子序列');
      ++obstacleIndex;
    }
    const complete = base.non_ground <= report.full_xyz_limit;
    if (complete) {
      const removed = new Map();
      for (const line of lines(fragment)) removed.set(line, (removed.get(line) || 0) + 1);
      const expected = lines(data(base, 'stage_obstacles.xyz')).filter(line => {
        const count = removed.get(line) || 0;
        if (!count) return true;
        removed.set(line, count - 1); return false;
      });
      assert.deepEqual(obstacle, expected, '完整ROI的稳定点序改变');
    }
    report.cases.push({ map: item.map, backend: item.backend, classification: item.ground_classify,
      removed_points: item.fragment_rejected, ground_unchanged: true, sampled_xy_aligned: true,
      complete_sequence_checked: complete, route_success: item.route?.success,
      before_geometry: base.geometry, after_geometry: item.geometry });
  }
  for (const [name, referenceName] of [['candidate_on_park_local_threads8', 'candidate_on'],
    ['candidate_off_park_local_threads8', 'candidate_off_park_local']]) {
    if (!fs.existsSync(path.join(root, name, 'summary.json'))) continue;
    const reference = new Map(summary(referenceName).cases.map(item => [key(item), item]));
    for (const item of summary(name).cases) {
      const base = reference.get(key(item)); assert.deepEqual(item.geometry, base.geometry);
      for (const file of [...masks.map(mask => `${mask}.raw`), ...stages.map(stage => `stage_${stage}.xyz`), 'path.json'])
        assert.equal(await hash(path.join(base.export_dir, file)), await hash(path.join(item.export_dir, file)), `串并行输出不同：${file}`);
      assert.equal(await hash(...arrayOffset(base)), await hash(...arrayOffset(item)), '完整地图/来源数组不同');
      report.threads.push({ mode: referenceName, map: item.map, backend: item.backend, output_equal: true, full_map_arrays_equal: true });
    }
  }
  for (const name of ['history_roi', 'history_roi_latest']) {
    const file = path.join(root, name, 'comparison.json');
    if (!fs.existsSync(file)) continue;
    const history = json(file);
    assert(history.historical_pending_preserved && history.pending_points === 13, '超限历史分量被改变');
    report[name] = history;
  }
  await fs.promises.writeFile(path.join(root, 'verification.json'), JSON.stringify(report, null, 2) + '\n', 'utf8');
  process.stdout.write(`真实地图比较通过：${report.cases.length}组，串并行${report.threads.length}组；${root}/verification.json\n`);
}
main().catch(error => { process.stderr.write(`真实地图比较失败：${error.message}\n`); process.exitCode = 1; });
