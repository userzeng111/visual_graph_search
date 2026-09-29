const fs = require('fs');
const path = require('path');

function parseXyz(file, maxPoints = 120000) {
  if (!fs.existsSync(file)) return null;
  const lines = fs.readFileSync(file, 'utf8').split(/\r?\n/);
  const step = Math.max(1, Math.ceil(lines.length / maxPoints));
  const xs = [], ys = [], zs = [];
  for (let index = 0; index < lines.length; index += step) {
    const values = lines[index].trim().split(/\s+/);
    if (values.length < 3) continue;
    xs.push(+values[0]); ys.push(+values[1]); zs.push(+values[2]);
  }
  return { xs, ys, zs };
}

function readExport(exportDir) {
  const meta = JSON.parse(fs.readFileSync(path.join(exportDir, 'meta.json'), 'utf8'));
  // 旧导出没有后端字段时保持兼容；自实现后端没有上游提交号，允许空版本号。
  if (meta.backend_id !== undefined) {
    if (!['local', 'grid_map', 'csf'].includes(meta.backend_id)) {
      throw new Error('地图后端元数据 backend_id 无效，请重新构建地图');
    }
    if (typeof meta.backend_label !== 'string' || !meta.backend_label.trim() || meta.backend_label.length > 128) {
      throw new Error('地图后端元数据 backend_label 无效，请重新构建地图');
    }
    const revision = meta.backend_revision;
    if (revision !== undefined && (typeof revision !== 'string' || revision.length > 128 ||
        (revision.length > 0 && !/^[0-9a-f]{40}$/.test(revision)))) {
      throw new Error('地图后端元数据 backend_revision 无效，请重新构建地图');
    }
    if (meta.backend_id !== 'local' && (typeof revision !== 'string' || !/^[0-9a-f]{40}$/.test(revision))) {
      throw new Error('开源地图后端缺少可追溯版本，请重新构建地图');
    }
  }
  const result = JSON.parse(fs.readFileSync(path.join(exportDir, 'path.json'), 'utf8'));
  const points = result.points || [];
  // 会话规划只改写 path.json；地图元信息中的初次路径统计可能已经过期。
  meta.path_count = points.length;
  meta.path_length = points.reduce((sum, p, i) =>
    sum + (i ? Math.hypot(p.x - points[i - 1].x, p.y - points[i - 1].y) : 0), 0);
  const region = fs.readFileSync(path.join(exportDir, 'region.raw'));
  const baseRegion = fs.readFileSync(path.join(exportDir, 'base_region.raw'));
  const lethal = fs.readFileSync(path.join(exportDir, 'lethal.raw'));
  const inflated = fs.readFileSync(path.join(exportDir, 'inflated.raw'));
  const layerMaskPath = path.join(exportDir, 'layer_mask.raw');
  const exportedLayerMask = fs.existsSync(layerMaskPath) ? fs.readFileSync(layerMaskPath) : null;
  const unclassifiedPath = path.join(exportDir, 'unclassified.raw');
  const exportedUnclassified = fs.existsSync(unclassifiedPath) ? fs.readFileSync(unclassifiedPath) : null;
  const occupiedPath = path.join(exportDir, 'occupied.raw');
  const exportedOccupied = fs.existsSync(occupiedPath) ? fs.readFileSync(occupiedPath) : null;
  const ceilingKnownPath = path.join(exportDir, 'ceiling_known.raw');
  const ceilingKnown = fs.existsSync(ceilingKnownPath) ? fs.readFileSync(ceilingKnownPath) : null;
  const nonLowCeilingKnownPath = path.join(exportDir, 'non_low_ceiling_known.raw');
  const nonLowCeilingKnown = fs.existsSync(nonLowCeilingKnownPath)
    ? fs.readFileSync(nonLowCeilingKnownPath) : null;
  const completionKindPath = path.join(exportDir, 'completion_kind.raw');
  const completionKind = fs.existsSync(completionKindPath) ? fs.readFileSync(completionKindPath) : null;
  const completionPath = path.join(exportDir, 'ground_completion.json');
  const groundCompletions = fs.existsSync(completionPath)
    ? JSON.parse(fs.readFileSync(completionPath, 'utf8')) : [];
  const size = meta.rows * meta.cols;
  if (meta.schema_version !== 2 || !Number.isSafeInteger(meta.rows) ||
      !Number.isSafeInteger(meta.cols) || !Number.isSafeInteger(size) || size <= 0 ||
      region.length !== size || baseRegion.length !== size || lethal.length !== size ||
      inflated.length !== size || meta.ground_z?.length !== size ||
      meta.ceiling_z?.length !== size || meta.cost?.length !== size ||
      (meta.non_low_ceiling_z !== undefined && meta.non_low_ceiling_z?.length !== size) ||
      (meta.reference_ground_z !== undefined && meta.reference_ground_z.length !== size) ||
      (exportedLayerMask !== null && exportedLayerMask.length !== size) ||
      (exportedUnclassified !== null && exportedUnclassified.length !== size) ||
      (exportedOccupied !== null && exportedOccupied.length !== size) ||
      (ceilingKnown !== null && ceilingKnown.length !== size) ||
      (nonLowCeilingKnown !== null && nonLowCeilingKnown.length !== size) ||
      ((meta.non_low_ceiling_z !== undefined) !== (nonLowCeilingKnown !== null)) ||
      (completionKind !== null && completionKind.length !== size)) {
    throw new Error('地图版本或图层长度不一致，请重新构建并运行 C++ 程序');
  }
  if (!Array.isArray(groundCompletions) || groundCompletions.length > size ||
      (completionKind !== null) !== fs.existsSync(completionPath)) {
    throw new Error('地面补全来源文件不一致，请重新构建地图');
  }
  const completed = new Set();
  for (const record of groundCompletions) {
    const i = record?.index;
    if (!Number.isInteger(i) || i < 0 || i >= size || completed.has(i) ||
        ![1, 2].includes(record.kind) || completionKind?.[i] !== record.kind ||
        !Number.isFinite(meta.ground_z[i]) || ![3, 4].includes(ceilingKnown?.[i]) ||
        record.clearance_inferred !== true || record.original_ground_z !== null ||
        record.original_ceiling_z !== null || !Array.isArray(record.source_cells) ||
        !record.source_cells.length || record.source_cells.some(cell =>
          !Number.isInteger(cell) || cell < 0 || cell >= size)) {
      throw new Error('地面补全记录或推断净空状态无效，请重新构建地图');
    }
    completed.add(i);
  }
  if (completionKind?.some((kind, i) => kind !== 0 && (!completed.has(i) || ![1, 2].includes(kind)))) {
    throw new Error('地面补全标记缺少对应来源记录，请重新构建地图');
  }
  if (nonLowCeilingKnown) {
    for (let i = 0; i < size; ++i) {
      const known = nonLowCeilingKnown[i];
      const ceiling = meta.non_low_ceiling_z[i];
      if (known > 4 || (known === 2 || known === 4) !== Number.isFinite(ceiling) ||
          (ceiling !== null && !Number.isFinite(ceiling))) {
        throw new Error('排除低障后的净空状态或数值不一致，请重新构建地图');
      }
    }
  }
  const layerMask = exportedLayerMask || region.map((value) =>
    value >= 0 && value <= 7 ? (1 << value) : (1 << 5));
  const unclassified = exportedUnclassified || region.map(() => 0);
  const occupied = exportedOccupied || region.map((_value, index) =>
    unclassified[index] || (layerMask[index] & 0x8e) !== 0 ? 1 : 0);
  for (let index = 0; index < size; ++index) {
    if (unclassified[index]) layerMask[index] = (layerMask[index] | 0x80) & ~0x20;
    else if (occupied[index]) layerMask[index] &= ~0x20;
  }
  return {
    payload: {
      meta,
      path: points,
      rows: meta.rows,
      cols: meta.cols,
      region: Array.from(region),
      baseRegion: Array.from(baseRegion),
      lethal: Array.from(lethal),
      inflated: Array.from(inflated),
      layerMask: Array.from(layerMask),
      unclassified: Array.from(unclassified),
      occupied: Array.from(occupied),
      ceilingKnown: ceilingKnown ? Array.from(ceilingKnown) : null,
      nonLowCeilingKnown: nonLowCeilingKnown ? Array.from(nonLowCeilingKnown) : null,
      completionKind: completionKind ? Array.from(completionKind) : null,
      groundCompletions,
      result,
    },
    stages: {
      raw: parseXyz(path.join(exportDir, 'stage_raw.xyz')),
      voxel: parseXyz(path.join(exportDir, 'stage_voxel.xyz')),
      filtered: parseXyz(path.join(exportDir, 'stage_filtered.xyz')),
      rejected: parseXyz(path.join(exportDir, 'stage_rejected.xyz')),
      terrain: parseXyz(path.join(exportDir, 'stage_terrain.xyz')),
      ground: parseXyz(path.join(exportDir, 'stage_ground.xyz')),
      candidates: parseXyz(path.join(exportDir, 'stage_candidates.xyz')),
      obstacles: parseXyz(path.join(exportDir, 'stage_obstacles.xyz')),
      relative: parseXyz(path.join(exportDir, 'stage_relative.xyz')),
    },
  };
}

// 原生算法输出不含车辆代价地图的栅格与路径文件，只读取其独立元数据。
function readNativeExport(exportDir) {
  const meta = JSON.parse(fs.readFileSync(path.join(exportDir, 'native_meta.json'), 'utf8'));
  if (!meta || typeof meta !== 'object' || meta.schema_version !== 1 || meta.mode !== 'native_output' ||
      !['grid_map', 'csf'].includes(meta.backend_id) ||
      typeof meta.backend_label !== 'string' || !meta.backend_label.trim() ||
      typeof meta.backend_revision !== 'string' || !/^[0-9a-f]{40}$/.test(meta.backend_revision)) {
    throw new Error('原生算法输出元数据无效，请重新运行原生输出');
  }
  const expectedStages = meta.backend_id === 'grid_map'
    ? ['raw', 'terrain']
    : ['raw', 'terrain', 'segmentation', 'ground', 'obstacles'];
  if (!Array.isArray(meta.stages) || meta.stages.length !== expectedStages.length ||
      meta.stages.some((stage, index) => stage !== expectedStages[index])) {
    throw new Error('原生算法输出阶段清单无效，请重新运行原生输出');
  }
  if (!meta.parameters || typeof meta.parameters !== 'object' || Array.isArray(meta.parameters)) {
    throw new Error('原生算法输出后端参数无效，请重新运行原生输出');
  }
  return {
    // 渲染层沿用后端参数摘要字段，但源数据始终保留 native_meta 的 parameters。
    meta: { ...meta, backend_parameters: meta.parameters },
    stages: expectedStages,
  };
}

function boundedNumber(text, name, minimum, maximum, integer = false) {
  if (typeof text !== 'string' || text.length === 0) throw new Error(`${name} 缺失`);
  const value = Number(text);
  if (!Number.isFinite(value) || value < minimum || value > maximum ||
      (integer && !Number.isInteger(value))) {
    throw new Error(`${name} 超出允许范围`);
  }
  return value;
}

function vehicleValues(options) {
  const values = String(options.vehicle || '2,1,1.5,0.5').split(',').map((v) => v.trim());
  if (values.length !== 4) throw new Error('车辆参数应为长、宽、高、顶部余量');
  return values.map((v, i) => boundedNumber(v, ['车长', '车宽', '车高', '顶部余量'][i], i === 3 ? 0 : 0.001, 100));
}

// 仅对影响代价地图的参数和源文件身份建立签名；点位、转弯参数不触发重建。
function mapSignature(options, { fsModule = fs, pathModule = path } = {}) {
  const [length, width, height, headroom] = vehicleValues(options);
  const pcd = pathModule.resolve(String(options.pcd || ''));
  let source = null;
  try { const stat = fsModule.statSync(pcd); source = [stat.size, stat.mtimeMs]; } catch (_) { /* CLI 将报告文件读取失败。 */ }
  const backend = options.groundBackend === undefined ? 'local' : options.groundBackend;
  if (!['local', 'grid_map', 'csf'].includes(backend)) throw new Error('未知地面后端');
  const number = (key, fallback, minimum = 0, integer = false) => {
    const raw = options[key];
    const value = raw === undefined || raw === '' ? fallback : Number(raw);
    if (!Number.isFinite(value) || value < minimum || (integer && !Number.isInteger(value))) {
      throw new Error(`建图参数 ${key} 无效`);
    }
    return value;
  };
  const values = [
    number('resolution', .2, .001), number('voxel', 0), number('groundVoxel', 6, .001),
    number('groundInlier', .12, .001), number('groundClassify', .06, .001),
    number('noiseRadius', .35, .001), number('noiseNeighbors', 3, 1, true),
    number('supportRadius', .35), number('obstacleGroundRadius', 3, .001), number('maxStep', .2),
    number('minInlierRatio', .5), number('minCoverageRatio', .2), number('groundClusterTolerance', .4, .001),
    number('gridClusterTolerance', .15, .001), number('gridMinClusterPoints', 2, 1, true),
    number('csfResolution', .5, .001), number('csfThreshold', .12, .001),
    number('csfRigidness', 2, 1, true), number('csfIterations', 500, 1, true),
  ];
  if (options.csfSlopeSmoothing !== undefined && typeof options.csfSlopeSmoothing !== 'boolean') {
    throw new Error('CSF 坡面后处理必须为布尔值');
  }
  return JSON.stringify([pcd.toLowerCase(), source, backend, values,
    options.csfSlopeSmoothing !== false, String(options.roi || '').replace(/\s/g, ''),
    height, headroom, !!options.terrainLimits, !!options.inflate, options.groundCompletion !== false,
    options.inflate ? [length, width, Number(options.margin ?? .2)] : null]);
}

function navigationArguments(options, mode) {
  const [length, width] = vehicleValues(options);
  const margin = boundedNumber(String(options.margin ?? .2), '安全余量', 0, 10);
  const radius = boundedNumber(String(options.radius || 4), '转弯半径', .001, 1000);
  const planner = options.planner || 'hybrid';
  if (!['hybrid', 'grid'].includes(planner)) throw new Error('未知规划器');
  if (options.via !== undefined && !Array.isArray(options.via)) throw new Error('中间点应为坐标列表');
  if (mode === 'plan' && (!options.start || !options.goal)) throw new Error('手动规划需要起点和终点');
  const coordinates = [options.start, ...(options.via || []), options.goal].filter((v) => v !== undefined && v !== '');
  if (coordinates.length < (mode === 'plan' ? 2 : 1) || coordinates.length > 256) {
    throw new Error('路径点数量超出范围（预检至少1点，规划至少2点，最多256点）');
  }
  const points = coordinates.map((text) => {
    if (typeof text !== 'string') throw new Error('路径点必须使用 x,y 或 x,y,yaw');
    const values = text.split(',').map((v) => v.trim());
    if (values.length < 2 || values.length > 3) throw new Error('路径点必须使用 x,y 或 x,y,yaw');
    return [boundedNumber(values[0], '路径点 X', -1e6, 1e6),
      boundedNumber(values[1], '路径点 Y', -1e6, 1e6),
      values.length === 3 ? boundedNumber(values[2], '车头朝向', -1e6, 1e6) : 'auto'].join(' ');
  });
  return { count: points.length, text: [length, width, margin, radius, planner,
    options.allowReverse ? 1 : 0, options.noSmooth ? 0 : 1, points.length, ...points].join(' ') };
}

function validateVtkCommand(command) {
  if (typeof command !== 'string' || command.length > 256) throw new Error('VTK 命令无效');
  const parts = command.trim().split(/\s+/);
  const stages = new Set(['raw', 'voxel', 'filtered', 'rejected', 'patches', 'terrain',
    'segmentation', 'relative', 'ground', 'ground_completion', 'obstacles', 'costmap', 'top']);
  if (parts[0] === 'view' && parts.length === 6 && stages.has(parts[1])) {
    const regionMask = boundedNumber(parts[2], '区域掩码', 0, 255, true);
    const overlayMask = boundedNumber(parts[3], '覆盖层掩码', 0, 63, true);
    const width = boundedNumber(parts[4], '视图宽度', 320, 1920, true);
    const height = boundedNumber(parts[5], '视图高度', 240, 1080, true);
    return `view ${parts[1]} ${regionMask} ${overlayMask} ${width} ${height}`;
  }
  if (parts[0] === 'focus' && parts.length === 4) {
    const x = boundedNumber(parts[1], '焦点 X', -1000000, 1000000);
    const y = boundedNumber(parts[2], '焦点 Y', -1000000, 1000000);
    const height = boundedNumber(parts[3], '视野高度', 0.001, 1000000);
    return `focus ${x} ${y} ${height}`;
  }
  if (parts[0] === 'drag' && parts.length === 4 && ['rotate', 'pan', 'zoom'].includes(parts[1])) {
    const dx = boundedNumber(parts[2], '拖动 X', -1000, 1000);
    const dy = boundedNumber(parts[3], '拖动 Y', -1000, 1000);
    return `drag ${parts[1]} ${dx} ${dy}`;
  }
  if (parts[0] === 'wheel' && parts.length === 2) return `wheel ${boundedNumber(parts[1], '滚轮值', -1000, 1000)}`;
  if ((parts[0] === 'reset' || parts[0] === 'close') && parts.length === 1) return parts[0];
  throw new Error('不支持的 VTK 命令');
}

module.exports = {
  mapSignature,
  navigationArguments,
  readExport,
  readNativeExport,
  validateVtkCommand,
};
