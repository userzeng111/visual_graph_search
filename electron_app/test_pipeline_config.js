'use strict';
const assert = require('assert/strict');
const fs = require('fs');
const path = require('path');
const config = require('./pipeline_config');
const { mapSignature } = require('./services/pipeline_data');
const { PcdNavigationService } = require('./services/pcd_navigation_service');

const defaults = config.normalize();
assert.equal(defaults.voxel, 0);
assert.equal(defaults.noiseFilterEnabled, true);
assert.equal(defaults.groundCompletion, true);
assert.equal(defaults.inflate, false);
assert.equal(defaults.postNoiseEnabled, true);
assert.equal(defaults.fragmentFilterEnabled, true);
assert(config.cliArguments({ fragmentFilterEnabled: false }).includes('--no-fragment-filter'));
assert.equal(defaults.processingThreads, 0);
assert.equal(defaults.timeLimit, 6);
assert.equal(defaults.maxExpansions, 150000);
for (const id of ['timeLimit', 'maxExpansions']) {
  assert.equal(config.validateField(config.fields.find(field => field.id === id), ''), false,
    `${id}的空输入必须由界面校验拒绝`);
}
const performanceGroup = config.groups.find(group => group.id === 'performance');
assert.match(performanceGroup.description, /之后发起的路径搜索/);
assert.match(performanceGroup.description, /按单次搜索计/);
assert.doesNotMatch(performanceGroup.description, /预检.*生效/);
assert.match(config.fields.find(field => field.id === 'timeLimit').hint, /之后的每次路径搜索各自受此时限约束/);
assert.match(config.fields.find(field => field.id === 'timeLimit').hint, /预检规则和耗时限制不受搜索预算影响/);
assert.match(config.fields.find(field => field.id === 'maxExpansions').hint, /之后发起的Hybrid A\*路径搜索/);
const html = fs.readFileSync(path.join(__dirname, 'index.html'), 'utf8');
assert.match(html, /线程数下次建图生效；搜索预算在之后的路径搜索中生效/);
assert.doesNotMatch(html, /更改路径搜索预算会清除当前路径并触发点位预检/);
const performanceArgs = config.cliArguments({ processingThreads: 16, timeLimit: 12.5, maxExpansions: 250000 });
assert.equal(performanceArgs[performanceArgs.indexOf('--threads') + 1], '16');
assert.equal(performanceArgs[performanceArgs.indexOf('--time-limit') + 1], '12.5');
assert.equal(performanceArgs[performanceArgs.indexOf('--max-expansions') + 1], '250000');
assert.equal(defaults.normalizeMaxCells, 4);
assert.equal(defaults.completionMaxSpan, 1);
for (const bad of [{ processingThreads: 65 }, { processingThreads: -1 }, { timeLimit: .09 },
  { timeLimit: 120.1 }, { maxExpansions: 999 }, { maxExpansions: 5000001 }, { postNoiseRadius: 0 },
  { normalizeMaxCells: 5 }, { normalizeMaxPoints: 13 }, { ghostMaxDepth: .19 }, { completionMaxCells: 10 }]) {
  assert.throws(() => config.normalize(bad), '新增参数不得越过已确认审核边界');
}
assert.equal(new Set(config.fields.map(field => field.id)).size, config.fields.length);
assert.equal(new Set(config.fields.map(field => field.option)).size, config.fields.length);
const options = config.toOptions({ values: { groundBackend: 'local', supportRadius: '0',
  minInlierRatio: '.7', ransacIters: '240', minPointsPerCell: '2' },
  checks: { noiseFilterEnabled: false, groundCompletion: false, localSurfaceGrowthEnabled: false } });
const args = config.cliArguments(options);
assert.equal(args[args.indexOf('--support-radius') + 1], '0');
assert.equal(args[args.indexOf('--ransac-iters') + 1], '240');
assert.equal(args[args.indexOf('--min-points') + 1], '2');
for (const flag of ['--no-noise', '--no-local-surface-growth', '--no-ground-completion']) assert(args.includes(flag));
assert(!args.includes('--csf-resolution'));
assert(config.cliArguments({ groundBackend: 'csf', csfSlopeSmoothing: false }).includes('--csf-no-slope-smoothing'));
// 小孔审核也读取法向阈值，切换后端后仍须传入用户配置。
for (const groundBackend of ['local', 'csf', 'grid_map']) {
  const sharedArgs = config.cliArguments({ groundBackend, groundMinNormalZ: .9 });
  assert.equal(sharedArgs[sharedArgs.indexOf('--ground-min-normal-z') + 1], '0.9');
}
for (const bad of [{ noiseFilterEnabled: 'false' }, { noiseRadius: 0 }, { csfRigidness: 4 },
  { minPointsPerCell: 1.5 }, { minCoverageRatio: 2 }, { groundClassify: .2 }, { supportRadius: [] },
  { csfIterations: 100001 }]) {
  assert.throws(() => config.normalize(bad));
}
const service = new PcdNavigationService();
for (const field of config.fields) {
  const original = { ...defaults, groundBackend: field.backends?.[0] || 'local' };
  const changed = { ...original, [field.option]: field.type === 'boolean' ? !field.default
    : field.type === 'select' ? 'csf' : field.default + (field.default === field.max ? -1 : 1) * (field.step ?? (field.integer ? 1 : .01)) };
  if (field.affectsMap === false) assert.equal(mapSignature(original), mapSignature(changed), `性能参数不得使地图签名失效：${field.id}`);
  else assert.notEqual(mapSignature(original), mapSignature(changed), `参数变化未使地图签名失效：${field.id}`);
  const actualArgs = service.buildArguments(changed, false, 'test-output', false, changed.groundBackend);
  const expectedArgs = config.cliArguments(changed);
  for (let index = 0; index < expectedArgs.length;) {
    const flag = expectedArgs[index++];
    assert(actualArgs.includes(flag), `服务丢失建图参数：${flag}`);
    if (index < expectedArgs.length && !expectedArgs[index].startsWith('--')) {
      assert.equal(actualArgs[actualArgs.indexOf(flag) + 1], expectedArgs[index++], `服务转换参数值错误：${flag}`);
    }
  }
}
assert.equal(mapSignature({}), mapSignature({ ...defaults, resolution: '.2', start: '1,2', radius: 8, margin: 1 }),
  '非膨胀模式下纯规划参数不应触发地图重建');
assert.notEqual(mapSignature({ inflate: true }), mapSignature({ inflate: true, margin: 1 }),
  '膨胀模式下安全余量必须参与地图签名');
assert.notEqual(mapSignature({}), mapSignature({ roi: '1,2,3,4' }), '局部范围必须参与地图签名');
console.log(`共享建图配置通过：${config.fields.length}项参数、CLI与签名、零值/关闭开关及跨字段校验`);
