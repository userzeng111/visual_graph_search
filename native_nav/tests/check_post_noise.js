'use strict';

// 两张真实地图、local/CSF 后端的分离后非地面去噪回归。仅依赖 Node 标准库。
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const fs = require('node:fs');
const path = require('node:path');
const { spawnSync } = require('node:child_process');
const { PcdNavigationService } = require('../../electron_app/services/pcd_navigation_service');

const root = path.resolve(__dirname, '../..');
const args = process.argv.slice(2);
const mapDefs = {
  park: path.join(root, 'PCD/maps/lio_park_GlobalMap.pcd'),
  garden: path.join(root, 'PCD/maps/lio_garden_GlobalMap.pcd'),
};
const backendNames = ['local', 'csf'];
const modeNames = ['baseline', 'off', 'post1', 'post8'];
const maskFiles = [
  'region.raw', 'base_region.raw', 'lethal.raw', 'inflated.raw', 'layer_mask.raw',
  'unclassified.raw', 'occupied.raw', 'ceiling_known.raw', 'completion_kind.raw',
  'non_low_ceiling_known.raw',
];
const arrayKeys = [
  'ground_z', 'ground_patch', 'ground_surface', 'ground_model_cell',
  'ground_evidence', 'reference_ground_z', 'ceiling_z', 'non_low_ceiling_z', 'cost',
];
const geometryKeys = ['rows', 'cols', 'resolution', 'origin_x', 'origin_y'];
const xyzFiles = [
  'stage_ground.xyz', 'stage_obstacles.xyz', 'stage_obstacles_before_noise.xyz',
  'stage_post_noise_rejected.xyz', 'stage_relative.xyz',
];

function parseOptions() {
  const parsed = { output: null, maps: null, backends: null, modes: null, reuse: false };
  for (let i = 0; i < args.length; ++i) {
    const token = args[i];
    const equal = token.indexOf('=');
    const flag = equal < 0 ? token : token.slice(0, equal);
    const value = equal < 0 ? null : token.slice(equal + 1);
    if (flag === '--reuse-existing') {
      parsed.reuse = true;
    } else if (['--output', '--maps', '--backends', '--modes'].includes(flag)) {
      const selected = value === null ? args[++i] : value;
      if (!selected || selected.startsWith('--')) throw new Error(`${flag} 缺少参数值`);
      const key = flag.slice(2);
      parsed[key] = selected;
    } else if (flag.startsWith('--')) {
      throw new Error(`未知参数：${token}`);
    } else if (parsed.output === null) {
      parsed.output = token;
    } else {
      throw new Error(`多余的位置参数：${token}`);
    }
  }

  const list = (cliValue, envName, fallback, allowed) => {
    const raw = cliValue ?? process.env[envName] ?? fallback.join(',');
    const values = raw.split(',').map(value => value.trim()).filter(Boolean);
    if (!values.length || values.some(value => !allowed.includes(value))) {
      throw new Error(`${envName} 仅支持：${allowed.join(', ')}`);
    }
    return [...new Set(values)];
  };
  const outputValue = parsed.output ?? process.env.PCDNAV_POST_NOISE_OUTPUT ??
    path.join(root, 'native_nav/validation/post_noise_20260930');
  return {
    output: path.isAbsolute(outputValue) ? outputValue : path.resolve(root, outputValue),
    maps: list(parsed.maps, 'PCDNAV_POST_NOISE_MAPS', ['park', 'garden'], Object.keys(mapDefs)),
    backends: list(parsed.backends, 'PCDNAV_POST_NOISE_BACKENDS', ['local', 'csf'], backendNames),
    modes: list(parsed.modes, 'PCDNAV_POST_NOISE_MODES', modeNames, modeNames),
    reuse: parsed.reuse || process.env.PCDNAV_POST_NOISE_REUSE === '1',
  };
}

function sha256Buffer(data) {
  return crypto.createHash('sha256').update(data).digest('hex');
}

async function sha256File(file) {
  const hash = crypto.createHash('sha256');
  for await (const chunk of fs.createReadStream(file)) hash.update(chunk);
  return hash.digest('hex');
}

function readJson(file) {
  return JSON.parse(fs.readFileSync(file, 'utf8'));
}

function safeReadJson(file) {
  try { return readJson(file); } catch (_) { return null; }
}

function buildEnvironment() {
  return new PcdNavigationService({ env: process.env }).buildEnvironment();
}

function selectedExecutable(mode, newCli, baselineCli) {
  return mode === 'baseline' ? baselineCli : newCli;
}

function modeArguments(mode) {
  if (mode === 'baseline') return [];
  if (mode === 'off') return ['--no-post-noise', '--threads', '1'];
  if (mode === 'post1') return ['--threads', '1'];
  return ['--threads', '8'];
}

function baseArguments(pcd, backend, exportDir) {
  const values = [
    '--pcd', pcd,
    '--export-dir', exportDir,
    '--costmap-only',
    '--ground-backend', backend,
    '--resolution', '0.2',
    '--voxel', '0',
    '--ground-voxel', '6',
    '--ground-inlier', '0.2',
    '--ground-classify', '0.2',
  ];
  if (backend === 'csf') values.push('--csf-threshold', '0.2');
  return values;
}

function pipelineStages(log) {
  return log.split(/\r?\n/).filter(line => line.startsWith('@@PIPELINE_STAGE '))
    .map(line => JSON.parse(line.slice('@@PIPELINE_STAGE '.length)));
}

function requireArtifacts(exportDir) {
  return fs.existsSync(path.join(exportDir, 'meta.json')) &&
    maskFiles.every(file => fs.existsSync(path.join(exportDir, file))) &&
    fs.existsSync(path.join(exportDir, 'stage_ground.xyz')) &&
    fs.existsSync(path.join(exportDir, 'stage_obstacles.xyz'));
}

function arrayHashes(meta) {
  const hashes = {};
  for (const key of arrayKeys) {
    assert(Array.isArray(meta[key]), `meta.json 缺少数组：${key}`);
    hashes[key] = sha256Buffer(Buffer.from(JSON.stringify(meta[key])));
  }
  return hashes;
}

async function summarizeRun({ mapId, backend, mode, runDir, exportDir,
  executable, exeHash, mapHash, signature, command, status, log }) {
  const metaPath = path.join(exportDir, 'meta.json');
  const meta = readJson(metaPath);
  assert.equal(meta.backend_id, backend, '实际后端与请求不符');
  assert.equal(meta.voxel_size, 0, '本轮必须关闭体素降采样');
  assert.equal(meta.resolution, 0.2, '代价地图分辨率不是 0.2 m');
  assert.equal(meta.ground_inlier_threshold, 0.2, '拟合阈值不是 0.2 m');
  assert.equal(meta.ground_classification_threshold, 0.2, '分类阈值不是 0.2 m');
  if (backend === 'csf') assert.equal(meta.backend_parameters?.threshold, 0.2, 'CSF阈值不是 0.2 m');

  const beforeNoise = mode === 'baseline'
    ? meta.obstacle_points
    : meta.non_ground_before_noise_points;
  assert.equal(meta.ground_points + beforeNoise, meta.filtered_points,
    '地面/非地面分离点数不守恒');
  if (mode === 'post1' || mode === 'post8') {
    assert.equal(meta.pipeline_parameters?.postNoiseEnabled, true, '后去噪模式没有启用滤波');
    assert.equal(meta.obstacle_points + meta.post_noise_rejected_points, beforeNoise,
      '后去噪保留点与剔除点不守恒');
  } else if (mode === 'off') {
    assert.equal(meta.pipeline_parameters?.postNoiseEnabled, false, '关闭模式仍启用了后去噪');
    assert.equal(meta.obstacle_points, beforeNoise, '关闭后去噪时非地面点数发生变化');
  }

  const masks = {};
  for (const file of maskFiles) masks[file] = await sha256File(path.join(exportDir, file));
  const xyz = {};
  for (const file of xyzFiles) {
    const fullPath = path.join(exportDir, file);
    if (fs.existsSync(fullPath)) xyz[file] = await sha256File(fullPath);
  }
  const totalMs = Number(/总耗时 (\d+) ms/.exec(log)?.[1]) || null;
  const stages = pipelineStages(log);
  const record = {
    success: true,
    map: mapId,
    backend,
    mode,
    executable,
    exe_sha256: exeHash,
    map_sha256: mapHash,
    signature,
    command,
    exit_code: status,
    export_dir: exportDir,
    meta_file: metaPath,
    run_log: path.join(runDir, 'run.log'),
    pipeline_stages_file: path.join(runDir, 'pipeline_stages.json'),
    elapsed_ms: totalMs,
    ground_separation_ms: meta.ground_separation_ms ?? null,
    post_noise_ms: meta.post_noise_ms ?? null,
    counts: {
      filtered: meta.filtered_points,
      ground: meta.ground_points,
      non_ground_before_noise: beforeNoise,
      non_ground_kept: meta.obstacle_points,
      post_noise_rejected: meta.post_noise_rejected_points ?? 0,
      occupied_cells: meta.occupied_cells ?? null,
      pending_cells: meta.pending_cells ?? null,
      effective_threads: meta.processing_threads ?? null,
    },
    geometry: Object.fromEntries(geometryKeys.map(key => [key, meta[key]])),
    xyz_sha256: xyz,
    raw_mask_sha256: masks,
    meta_array_sha256: arrayHashes(meta),
    pipeline_stages: stages,
  };
  fs.writeFileSync(record.pipeline_stages_file, JSON.stringify(stages, null, 2) + '\n', 'utf8');
  return record;
}

function cacheMatches(record, expected) {
  return record?.success === true && record.exe_sha256 === expected.exeHash &&
    record.map_sha256 === expected.mapHash && record.signature === expected.signature &&
    fs.existsSync(record.run_log) && fs.existsSync(record.meta_file) &&
    fs.existsSync(record.pipeline_stages_file) &&
    maskFiles.every(file => fs.existsSync(path.join(record.export_dir, file))) &&
    Object.keys(record.xyz_sha256 || {}).every(file =>
      fs.existsSync(path.join(record.export_dir, file))) &&
    fs.existsSync(path.join(record.export_dir, 'stage_ground.xyz')) &&
    fs.existsSync(path.join(record.export_dir, 'stage_obstacles.xyz'));
}

function loadMeta(record) {
  return readJson(record.meta_file);
}

function compareGeometryAndArrays(first, second, label) {
  const firstMeta = loadMeta(first);
  const secondMeta = loadMeta(second);
  for (const key of geometryKeys) {
    assert.equal(firstMeta[key], secondMeta[key], `${label}: 地图几何 ${key} 不一致`);
  }
  for (const key of arrayKeys) {
    // JSON 中的 null 表示原始 NaN；deepStrictEqual 保持逐格精确对照。
    assert.deepStrictEqual(firstMeta[key], secondMeta[key], `${label}: ${key} 逐格不一致`);
  }
  for (const file of maskFiles) {
    assert.equal(first.raw_mask_sha256[file], second.raw_mask_sha256[file],
      `${label}: ${file} 不一致`);
  }
  return { firstMeta, secondMeta };
}

function maskDifference(first, second) {
  const a = fs.readFileSync(path.join(first.export_dir, 'occupied.raw'));
  const b = fs.readFileSync(path.join(second.export_dir, 'occupied.raw'));
  assert.equal(a.length, b.length, '占据掩码尺寸改变');
  let changed = 0, before = 0, after = 0;
  for (let i = 0; i < a.length; ++i) {
    if (a[i] !== b[i]) ++changed;
    if (a[i] !== 0) ++before;
    if (b[i] !== 0) ++after;
  }
  const changedByMask = {};
  for (const file of maskFiles) {
    const x = fs.readFileSync(path.join(first.export_dir, file));
    const y = fs.readFileSync(path.join(second.export_dir, file));
    assert.equal(x.length, y.length, `${file} 尺寸改变`);
    let count = 0;
    for (let i = 0; i < x.length; ++i) if (x[i] !== y[i]) ++count;
    changedByMask[file] = count;
  }
  return { occupied_cells_before: before, occupied_cells_after: after,
    occupied_cells_changed: changed, changed_by_mask: changedByMask };
}

function compareCase(mapId, backend, summaries) {
  const byMode = summaries.get(`${mapId}/${backend}`) || {};
  const result = { map: mapId, backend, comparisons: {} };
  const baseline = byMode.baseline;
  const off = byMode.off;
  const post1 = byMode.post1;
  const post8 = byMode.post8;

  if (baseline && off) {
    const { firstMeta, secondMeta } = compareGeometryAndArrays(baseline, off,
      `${mapId}/${backend} baseline→off`);
    assert.equal(firstMeta.ground_points, secondMeta.ground_points, '关闭后滤地面点数变化');
    assert.equal(firstMeta.obstacle_points, secondMeta.obstacle_points, '关闭后滤非地面点数变化');
    assert.equal(baseline.xyz_sha256['stage_ground.xyz'], off.xyz_sha256['stage_ground.xyz'],
      '关闭后滤地面XYZ变化');
    assert.equal(baseline.xyz_sha256['stage_obstacles.xyz'], off.xyz_sha256['stage_obstacles.xyz'],
      '关闭后滤非地面XYZ变化');
    result.comparisons.baseline_vs_off = { identical: true,
      masks: Object.keys(maskFiles).length, meta_arrays: arrayKeys.length,
      ground_xyz_sha256: off.xyz_sha256['stage_ground.xyz'],
      obstacles_xyz_sha256: off.xyz_sha256['stage_obstacles.xyz'] };
  }

  if (off && post1) {
    const offMeta = loadMeta(off);
    const postMeta = loadMeta(post1);
    for (const key of geometryKeys) assert.equal(offMeta[key], postMeta[key],
      `后去噪不应改变地图几何：${key}`);
    assert.equal(off.xyz_sha256['stage_ground.xyz'], post1.xyz_sha256['stage_ground.xyz'],
      '后去噪改变了地面点');
    assert.equal(off.xyz_sha256['stage_obstacles.xyz'],
      post1.xyz_sha256['stage_obstacles_before_noise.xyz'], '后去噪前非地面点与关闭模式不同');
    assert.equal(offMeta.obstacle_points, postMeta.non_ground_before_noise_points,
      '后去噪前非地面点数量与关闭模式不同');
    assert.equal(postMeta.obstacle_points + postMeta.post_noise_rejected_points,
      postMeta.non_ground_before_noise_points, '后去噪点数不守恒');
    result.comparisons.off_vs_post1 = {
      ground_unchanged: true,
      non_ground_input_unchanged: true,
      geometry_unchanged: true,
      occupancy: maskDifference(off, post1),
      counts: post1.counts,
      timings_ms: { separation: post1.ground_separation_ms, post_noise: post1.post_noise_ms,
        total: post1.elapsed_ms },
    };
  }

  if (post1 && post8) {
    compareGeometryAndArrays(post1, post8, `${mapId}/${backend} threads1→8`);
    for (const file of xyzFiles) {
      assert.equal(post1.xyz_sha256[file], post8.xyz_sha256[file],
        `线程数改变了点云分类：${file}`);
    }
    const meta1 = loadMeta(post1), meta8 = loadMeta(post8);
    for (const key of ['ground_points', 'obstacle_points', 'non_ground_before_noise_points',
      'post_noise_rejected_points', 'filtered_points']) {
      assert.equal(meta1[key], meta8[key], `线程数改变点数：${key}`);
    }
    result.comparisons.threads1_vs_8 = { identical: true,
      timings_ms: {
        threads1: { separation: post1.ground_separation_ms, post_noise: post1.post_noise_ms,
          total: post1.elapsed_ms },
        threads8: { separation: post8.ground_separation_ms, post_noise: post8.post_noise_ms,
          total: post8.elapsed_ms },
      } };
  }
  return result;
}

async function main() {
  const config = parseOptions();
  fs.mkdirSync(config.output, { recursive: true });
  const newCli = path.resolve(process.env.PCDNAV_POST_NOISE_CLI ||
    path.join(root, 'native_nav/build/bin/Release/pcdnav_cli.exe'));
  const baselineCli = path.resolve(process.env.PCDNAV_POST_NOISE_BASELINE ||
    path.join(config.output, 'pcdnav_cli_baseline.exe'));
  const env = buildEnvironment();
  const exeHashes = {};
  const summaries = new Map();
  const runCommands = [];

  for (const mapId of config.maps) {
    const pcd = mapDefs[mapId];
    assert(fs.existsSync(pcd), `缺少真实地图：${pcd}`);
    const mapHash = await sha256File(pcd);
    for (const backend of config.backends) {
      const caseKey = `${mapId}/${backend}`;
      const caseDir = path.join(config.output, `${mapId}_${backend}`);
      fs.mkdirSync(caseDir, { recursive: true });
      const byMode = {};
      summaries.set(caseKey, byMode);

      for (const mode of modeNames) {
        const executable = selectedExecutable(mode, newCli, baselineCli);
        const shouldRun = config.modes.includes(mode);
        if (!fs.existsSync(executable)) {
          if (shouldRun) throw new Error(`找不到 ${mode} 可执行文件：${executable}`);
          continue;
        }
        if (!exeHashes[executable]) {
          exeHashes[executable] = await sha256File(executable);
        }
        const flags = [...baseArguments(pcd, backend, '<EXPORT_DIR>'), ...modeArguments(mode)];
        const signature = sha256Buffer(Buffer.from(JSON.stringify({ mapId, backend, mode,
          pcd, flags, exeHash: exeHashes[executable] })));
        const runDir = path.join(caseDir, mode);
        const summaryFile = path.join(runDir, 'summary.json');
        const cached = config.reuse ? safeReadJson(summaryFile) : null;
        if (cacheMatches(cached, { exeHash: exeHashes[executable], mapHash, signature })) {
          byMode[mode] = { ...cached, reused: true };
          console.log(`复用 ${mapId}/${backend}/${mode}：exe SHA-256 一致`);
          continue;
        }
        if (!shouldRun) continue;

        fs.mkdirSync(runDir, { recursive: true });
        const exportDir = path.join(runDir, 'exports', `${Date.now()}_${process.pid}`);
        fs.mkdirSync(path.dirname(exportDir), { recursive: true });
        const command = [...baseArguments(pcd, backend, exportDir), ...modeArguments(mode)];
        runCommands.push([executable, ...command]);
        const run = spawnSync(executable, command, {
          cwd: root, env, encoding: 'utf8', windowsHide: true,
          timeout: 900000, maxBuffer: 128 * 1024 * 1024,
        });
        const log = `${run.stdout || ''}\n${run.stderr || ''}`;
        fs.writeFileSync(path.join(runDir, 'run.log'), log, 'utf8');
        fs.writeFileSync(path.join(runDir, 'command.json'), JSON.stringify({ executable,
          args: command, exit_code: run.status, error: run.error?.message || null }, null, 2) + '\n', 'utf8');
        if (run.error || run.status !== 0) {
          fs.writeFileSync(path.join(runDir, 'failure.json'), JSON.stringify({
            map: mapId, backend, mode, exit_code: run.status,
            error: run.error?.message || null, pipeline_stages: pipelineStages(log),
            run_log: path.join(runDir, 'run.log'),
          }, null, 2) + '\n', 'utf8');
          if (run.error) throw run.error;
          throw new Error(`${mapId}/${backend}/${mode} 退出码 ${run.status}，详见 ${path.join(runDir, 'run.log')}`);
        }
        assert(requireArtifacts(exportDir),
          `${mapId}/${backend}/${mode} 缺少导出文件`);

        const record = await summarizeRun({ mapId, backend, mode, runDir, exportDir,
          executable, exeHash: exeHashes[executable], mapHash, signature, command,
          status: run.status, log });
        record.run_log = path.join(runDir, 'run.log');
        record.command_file = path.join(runDir, 'command.json');
        fs.writeFileSync(summaryFile, JSON.stringify(record, null, 2) + '\n', 'utf8');
        byMode[mode] = record;
        console.log(`完成 ${mapId}/${backend}/${mode}：${record.elapsed_ms} ms，地面 ${record.counts.ground}，非地面 ${record.counts.non_ground_kept}`);
      }
    }
  }

  const comparisons = [];
  for (const mapId of config.maps) for (const backend of config.backends) {
    comparisons.push(compareCase(mapId, backend, summaries));
  }
  fs.writeFileSync(path.join(config.output, 'commands.json'), JSON.stringify(runCommands, null, 2) + '\n', 'utf8');
  fs.writeFileSync(path.join(config.output, 'summary.json'), JSON.stringify({
    maps: config.maps, backends: config.backends, selected_modes: config.modes,
    reused_existing: config.reuse, parameters: { resolution: .2, voxel: 0,
      ground_inlier: .2, ground_classify: .2, csf_threshold: .2 },
    comparisons,
    runs: [...summaries.entries()].map(([key, modes]) => ({ key, modes })),
  }, null, 2) + '\n', 'utf8');
  console.log(`回归结果写入：${config.output}`);
}

main().catch(error => {
  console.error(error.stack || error.message || String(error));
  process.exitCode = 1;
});
