'use strict';

// 真实地图回归：直接用 Node 调用算法服务，不启动 Electron 或页面。
const assert = require('assert');
const fs = require('fs');
const path = require('path');
const { PcdNavigationService } = require('./services/pcd_navigation_service');

const root = path.resolve(__dirname, '..');
const pcd = path.resolve(process.argv[2] || path.join(root, 'PCD/maps/lio_garden_GlobalMap.pcd'));
const output = path.resolve(process.argv[3] || path.join(root, 'native_nav/validation/mvc_20260928/service'));

async function main() {
  fs.mkdirSync(output, { recursive: true });
  const service = new PcdNavigationService();
  const logs = [];
  const started = Date.now();
  const summary = { pcd, success: false, error: '', options: {
    pcd, embeddedView: false, autoGoals: true,
    groundBackend: 'local', groundInlier: .2, groundClassify: .2, csfThreshold: .2,
  } };
  try {
    assert(fs.existsSync(pcd), '真实PCD地图不存在');
    const result = await service.runPipeline(summary.options, {
      sessionKey: 'node-service-validation',
      onLog: text => { logs.push(text); process.stdout.write(text); },
    });
    summary.exportDir = result.exportDir;
    summary.code = result.code;
    summary.message = result.message || result.payload?.result?.message || '';
    assert(result.ok && result.payload, `独立服务建图/规划失败：${summary.message || result.log}`);
    const { meta, result: plan } = result.payload;
    assert(meta.rows > 0 && meta.cols > 0, '服务未返回有效代价地图');
    assert.strictEqual(meta.backend_id, 'local', '实际算法后端不匹配');
    assert.strictEqual(plan.success, true, '自动路线规划失败');
    summary.map = { rows: meta.rows, cols: meta.cols, resolution: meta.resolution, backend: meta.backend_id };
    summary.plan = plan;
    summary.success = true;
  } catch (error) {
    summary.error = error.stack || String(error);
    throw error;
  } finally {
    service.closeActiveSession();
    summary.elapsedMs = Date.now() - started;
    fs.writeFileSync(path.join(output, 'service_check.json'), JSON.stringify(summary, null, 2) + '\n', 'utf8');
    fs.writeFileSync(path.join(output, 'service.log'), logs.join(''), 'utf8');
  }
}

main().then(() => console.log(`独立Node算法服务验证通过：${output}`)).catch(error => {
  console.error(`独立Node算法服务验证失败：${error.stack || error}`);
  process.exitCode = 1;
});
