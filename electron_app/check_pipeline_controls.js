'use strict';

// 使用同一真实ROI核查参数落地、阶段开关及两个后端共用的前处理结果。
const assert = require('assert/strict');
const fs = require('fs');
const path = require('path');
const crypto = require('crypto');
const config = require('./pipeline_config');
const { PcdNavigationService } = require('./services/pcd_navigation_service');

const root = path.resolve(__dirname, '..');
const pcd = path.resolve(process.argv[2] || path.join(root, 'PCD/maps/lio_park_GlobalMap.pcd'));
const output = path.resolve(process.argv[3] || path.join(root, 'native_nav/validation/pipeline_20260929/controls'));
const common = {
  pcd, roi: '110,248,122,268', embeddedView: false, costmapOnly: true,
  voxel: .1, noiseFilterEnabled: false, noiseRadius: .3, noiseNeighbors: 4, supportRadius: 0,
  groundInlier: .2, groundClassify: .2, groundLowPercentile: 25, groundMinNormalZ: .9,
  groundMaxRms: .1, ransacIters: 80, minInliers: 5, minInlierRatio: .45,
  minCoverageRatio: .15, groundClusterTolerance: .45, localSurfaceGrowthEnabled: false,
  minPointsPerCell: 2, maxStep: .15, terrainLimits: false, inflate: false,
  groundNormalizationEnabled: false, groundGhostRemovalEnabled: false, groundCompletion: false,
  processingThreads: 2, postNoiseEnabled: false, postNoiseRadius: .3, postNoiseNeighbors: 4,
  normalizeMaxCells: 3, normalizeMaxPoints: 10, normalizeMaxDepth: .1, normalizeMinNeighbors: 6,
  ghostMaxCells: 3, ghostMaxPoints: 10, ghostMaxDepth: .15, ghostMinNeighbors: 5, ghostMeanNeighbors: 6,
  completionMaxCells: 4, completionMaxSpan: .8,
  csfResolution: .4, csfThreshold: .2, csfRigidness: 3, csfIterations: 100, csfSlopeSmoothing: false,
};
const hash = file => crypto.createHash('sha256').update(fs.readFileSync(file)).digest('hex');

async function main() {
  fs.mkdirSync(output, { recursive: true });
  const summary = { pcd, success: false, runs: [], error: '' };
  try {
    for (const groundBackend of ['local', 'csf']) {
      const options = { ...common, groundBackend };
      const expected = config.normalize(options);
      const logs = [];
      const service = new PcdNavigationService();
      try {
        const result = await service.runPipeline(options, { onLog: text => logs.push(text) });
        assert(result.ok && result.payload, `${groundBackend}建图失败：${result.log || result.message}`);
        const meta = result.payload.meta;
        assert(meta.pipeline_parameters, '缺少实际生效的参数记录');
        for (const field of config.fields) {
          if (field.backends && !field.backends.includes(groundBackend)) continue;
          assert.equal(meta.pipeline_parameters[field.option], expected[field.option], `${groundBackend}参数未生效：${field.option}`);
        }
        const stages = logs.join('').split(/\r?\n/).filter(line => line.startsWith('@@PIPELINE_STAGE '))
          .map(line => JSON.parse(line.slice('@@PIPELINE_STAGE '.length)));
        for (const stage of ['load', 'roi', 'voxel', 'noise', 'ground', 'post_noise',
          'classification', 'normalization', 'ghost_removal', 'completion', 'costmap', 'plan']) {
          assert(stages.some(item => item.stage === stage && item.elapsed_ms >= 0), `缺少有效阶段计时：${stage}`);
        }
        const voxel = stages.find(stage => stage.stage === 'voxel');
        const noise = stages.find(stage => stage.stage === 'noise');
        assert.equal(voxel.skipped, false);
        assert(voxel.output_count > 0 && voxel.output_count <= voxel.input_count);
        assert.equal(noise.skipped, true);
        assert.equal(noise.input_count, noise.output_count);
        for (const name of ['post_noise', 'normalization', 'ghost_removal', 'completion']) {
          assert.equal(stages.find(stage => stage.stage === name).skipped, true, `${name}关闭后仍执行`);
        }
        assert.equal(meta.post_noise_rejected_points, 0);
        assert.equal(meta.non_ground_before_noise_points, meta.obstacle_points);
        const costmap = stages.find(stage => stage.stage === 'costmap');
        assert.equal(costmap.input_kind, 'points');
        assert.equal(costmap.output_kind, 'cells');
        assert.equal(costmap.output_count, meta.rows * meta.cols);
        assert.equal(stages.find(stage => stage.stage === 'plan').skipped, true);
        assert.equal(meta.normalized_ground_points, 0);
        assert.equal(meta.removed_ghost_points, 0);
        assert.equal(meta.ground_completion_cells, 0);
        const filtered = path.join(result.exportDir, 'stage_filtered.xyz');
        assert(fs.existsSync(filtered), '缺少共用前处理点云导出');
        summary.runs.push({ backend: groundBackend, options, exportDir: result.exportDir,
          parameters: meta.pipeline_parameters, stages, filteredSha256: hash(filtered),
          rows: meta.rows, cols: meta.cols });
        fs.writeFileSync(path.join(output, `${groundBackend}.log`), logs.join(''), 'utf8');
      } finally { service.closeActiveSession(); }
    }
    assert.equal(summary.runs[0].filteredSha256, summary.runs[1].filteredSha256, '自实现和CSF没有复用相同的前处理语义');
    summary.success = true;
  } catch (error) {
    summary.error = error.stack || String(error);
    throw error;
  } finally {
    fs.writeFileSync(path.join(output, 'controls_check.json'), JSON.stringify(summary, null, 2) + '\n', 'utf8');
  }
}
main().then(() => console.log(`真实地图流程参数与公共前处理验证通过：${output}`)).catch(error => {
  console.error(error.stack || error);
  process.exitCode = 1;
});
