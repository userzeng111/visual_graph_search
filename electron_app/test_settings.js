'use strict';

const assert = require('assert/strict');
const fs = require('fs');
const os = require('os');
const path = require('path');
const pipeline = require('./pipeline_config');
const { readSettings, writeSettings } = require('./settings');

const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-settings-check-'));
const file = path.join(directory, 'pcd-nav', 'settings.json');
try {
  assert.deepEqual(readSettings(file), { settings: {}, warning: '' });
  const sample = {
    values: { ...Object.fromEntries(pipeline.fields.filter(field => field.type !== 'boolean')
      .map(field => [field.id, String(field.default)])),
      veh: '3.2,1.8,1.6,0', radius: '5.5', margin: '0', res: '0.15', voxel: '0',
      groundVoxel: '8', groundInlier: '0.15', groundClassify: '0.08', noiseRadius: '0.45',
      noiseNeighbors: '4', supportRadius: '0', obstacleGroundRadius: '4', maxStep: '0',
      groundBackend: 'csf', gridClusterTolerance: '.2', gridMinClusterPoints: '5',
      csfResolution: '.4', csfThreshold: '.1', csfRigidness: '3', csfIterations: '600',
      processingThreads: '4', postNoiseRadius: '.4', postNoiseNeighbors: '5',
      normalizeMaxCells: '3', normalizeMaxPoints: '10', normalizeMaxDepth: '.1', normalizeMinNeighbors: '6',
      ghostMaxCells: '3', ghostMaxPoints: '10', ghostMaxDepth: '.15', ghostMinNeighbors: '5', ghostMeanNeighbors: '6',
      completionMaxCells: '4', completionMaxSpan: '.8',
      planner: 'grid', stageSel: 'terrain', start: '1,2', roi: '0,0,1,1' },
    checks: { ...Object.fromEntries(pipeline.fields.filter(field => field.type === 'boolean')
      .map(field => [field.id, !field.default])),
      reverse: true, smooth: false, showCompletion: false, csfSlopeSmoothing: false },
    details: { mapSettings: true, backendSettings: true, vehicleSettings: false, inspectSettings: true, logPanel: false },
    regionMask: 0, overlayMask: 0, panel: 'dbg', pcd: '不应保存.pcd', via: ['3,4'],
  };
  const saved = writeSettings(file, sample);
  const loaded = readSettings(file);
  assert.deepEqual(loaded, saved, '关闭重开后的配置必须一致');
  for (const field of pipeline.fields) {
    const section = field.type === 'boolean' ? 'checks' : 'values';
    assert.equal(loaded.settings[section][field.id], sample[section][field.id], `建图参数未持久化：${field.id}`);
  }
  assert.equal(loaded.settings.values.voxel, '0');
  assert.equal(loaded.settings.values.groundBackend, 'csf');
  assert.equal(loaded.settings.values.csfIterations, '600');
  assert.equal(loaded.settings.checks.csfSlopeSmoothing, false);
  assert.equal(loaded.settings.checks.smooth, false);
  assert.equal(loaded.settings.overlayMask, 0);
  assert(!('pcd' in loaded.settings) && !('via' in loaded.settings));
  assert(!('start' in loaded.settings.values) && !('roi' in loaded.settings.values), '地图与点位不能写入配置');

  const partial = writeSettings(file, { values: { veh: '无效', radius: 'Infinity', noiseNeighbors: '1.2', stageSel: '旧阶段',
    groundBackend: 'unknown', csfRigidness: '4' }, checks: { smooth: 'false', reverse: false, csfSlopeSmoothing: 'false' }, regionMask: -1 }, loaded.settings);
  assert(partial.warning.includes('车辆尺寸'));
  assert.equal(partial.settings.values.veh, sample.values.veh);
  assert.equal(partial.settings.values.radius, '5.5');
  assert.equal(partial.settings.values.noiseNeighbors, '4');
  assert.equal(partial.settings.values.stageSel, 'terrain');
  assert.equal(partial.settings.values.groundBackend, 'csf');
  assert.equal(partial.settings.values.csfRigidness, '3');
  assert.equal(partial.settings.checks.csfSlopeSmoothing, false);
  assert.equal(partial.settings.checks.reverse, false);
  assert.equal(partial.settings.checks.smooth, false);
  assert.equal(partial.settings.regionMask, 0);

  const beforeFailure = fs.readFileSync(file, 'utf8');
  const rename = fs.renameSync;
  fs.renameSync = () => { const error = new Error('模拟写入失败'); error.code = 'EACCES'; throw error; };
  try {
    assert.throws(() => writeSettings(file, { values: { radius: '7' } }, partial.settings), /配置保存失败/);
  } finally { fs.renameSync = rename; }
  assert.equal(fs.readFileSync(file, 'utf8'), beforeFailure, '替换失败必须保留原配置');
  assert(!fs.existsSync(`${file}.${process.pid}.tmp`), '替换失败应清理临时文件');

  const read = fs.readFileSync;
  fs.readFileSync = () => { const error = new Error('模拟读取失败'); error.code = 'EACCES'; throw error; };
  try { assert.throws(() => readSettings(file), /配置读取失败/, '无法读取时不能伪装为缺少配置'); }
  finally { fs.readFileSync = read; }

  fs.writeFileSync(file, '{损坏的配置');
  const broken = readSettings(file);
  assert.deepEqual(broken.settings, {});
  assert(broken.warning.includes('默认设置') && broken.warning.includes('备份'));
  const backup = fs.readdirSync(path.dirname(file)).find(name => name.startsWith('settings.json.invalid-'));
  assert.equal(fs.readFileSync(path.join(path.dirname(file), backup), 'utf8'), '{损坏的配置');
  writeSettings(file, saved.settings);
  assert.deepEqual(readSettings(file).settings, saved.settings, '损坏后仍应能正常保存');
  console.log('配置持久化验证通过：恢复、零值/勾选、点位排除、非法字段、损坏备份及写入失败保护');
} finally {
  const resolved = path.resolve(directory);
  assert.equal(path.dirname(resolved), path.resolve(os.tmpdir()));
  assert(path.basename(resolved).startsWith('pcdnav-settings-check-'));
  fs.rmSync(resolved, { recursive: true, force: true });
}
