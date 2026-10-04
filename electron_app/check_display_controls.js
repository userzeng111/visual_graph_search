'use strict';

// 真实ROI验证点大小、完整阶段说明与地图不变性；PCDNAV_CLI可指定隔离构建。
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { createHash } = require('node:crypto');
const { PcdNavigationService } = require('./services/pcd_navigation_service');
const root = path.resolve(__dirname, '..');
const output = path.resolve(process.argv[2] || path.join(root, 'native_nav/validation/vtk_point_size_20261004/display'));
const pcd = path.resolve(process.argv[3] || path.join(root, 'PCD/maps/lio_park_GlobalMap.pcd'));
fs.mkdirSync(output, { recursive: true });
const hash = bytes => createHash('sha256').update(bytes).digest('hex');
const sessionKey = '显示参数回归';
const service = new PcdNavigationService({ tempDir: output });
const logs = [];
let frame;
const summary = { passed: false, cli: service.executable, frames: [], error: '' };
const snapshot = directory => Object.fromEntries(fs.readdirSync(directory)
  .filter(name => name.endsWith('.raw') || ['meta.json', 'path.json'].includes(name))
  .map(name => [name, hash(fs.readFileSync(path.join(directory, name)))]));
async function capture(stage, pointSize, suffix = '') {
  const command = 'view ' + stage + ' 255 3 640 300' + (pointSize === undefined ? '' : ' ' + pointSize);
  await service.vtkCommand(command, { sessionKey });
  assert(frame && frame.description && !frame.description.includes('\uFFFD'), '帧缺少有效完整说明');
  const bytes = Buffer.from(frame.image.split(',')[1], 'base64');
  const name = stage + '_' + (pointSize === undefined ? 'legacy-default-1px' : pointSize + 'px') + suffix;
  fs.writeFileSync(path.join(output, name + '.png'), bytes);
  fs.writeFileSync(path.join(output, name + '.txt'), frame.description, 'utf8');
  const item = { command, name, sha256: hash(bytes), description: frame.description };
  summary.frames.push(item);
  return item;
}
(async () => {
  try {
    const result = await service.runPipeline({ pcd, roi: '110,248,122,268', groundBackend: 'local',
      embeddedView: true, costmapOnly: true }, { sessionKey, onLog: text => logs.push(text), onFrame: value => { frame = value; } });
    assert(result.ok && result.payload, '真实ROI建图失败');
    summary.exportDir = result.exportDir;
    summary.before = snapshot(result.exportDir);
    for (const stage of ['raw', 'post_noise', 'normalized_ground', 'costmap']) {
      const initial = await capture(stage, 1);
      const middle = await capture(stage, 3);
      const larger = await capture(stage, 20);
      assert.notEqual(initial.sha256, middle.sha256, stage + '的2像素增量没有改变画面');
      assert.notEqual(middle.sha256, larger.sha256, stage + '的最大点径没有改变画面');
      const restored = await capture(stage, undefined);
      assert.equal(initial.sha256, restored.sha256, '旧六段view命令应恢复1像素默认点径');
      assert.equal(initial.description, middle.description, '点径不得改变阶段统计');
      assert.equal(initial.description, larger.description, '点径不得改变阶段统计');
    }
    const completion = await capture('ground_completion', 1);
    assert.equal(completion.sha256, (await capture('ground_completion', 3)).sha256, '点径不得改变补全网格面');
    assert.equal(completion.sha256, (await capture('ground_completion', 20)).sha256, '最大点径不得改变补全网格面');
    assert(completion.description.includes('净空推断独立标记'), '完整补全说明不可丢失安全语义');
    for (const value of ['0', '0.5', '1.5', '20.1', '21', 'NaN']) {
      await assert.rejects(service.queueVtkCommand(service.activeViewer, 'view raw 255 3 640 300 ' + value), /点大小/,
        '原生侧必须拒绝非法点径并立即返回包含“点大小”的具体错误');
    }
    await assert.rejects(service.queueVtkCommand(service.activeViewer, 'view raw 255 3 640 300 2 extra'), /参数过多/,
      '原生侧必须拒绝带多余参数的视图命令');
    summary.after = snapshot(result.exportDir);
    assert.deepEqual(summary.after, summary.before, '显示调整改变了地图或规划导出');
    assert(logs.some(text => text.startsWith('@@PIPELINE_STAGE ')), '服务必须保留阶段进度供界面解析');
    summary.passed = true;
  } catch (error) { summary.error = error.stack || String(error); throw error; }
  finally {
    service.closeActiveSession();
    fs.writeFileSync(path.join(output, 'summary.json'), JSON.stringify(summary, null, 2) + '\n', 'utf8');
    fs.writeFileSync(path.join(output, 'run.log'), logs.join(''), 'utf8');
  }
})().then(() => console.log('真实显示参数回归通过：' + output)).catch(error => { console.error(error); process.exitCode = 1; });
