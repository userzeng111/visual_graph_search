'use strict';

// 原生输出的只读定量核查。只读取 native_output 导出，不调用项目地面/代价图管线。
// 复现：node evaluate_native_outputs.js ../native_outputs_20260921 .
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');

const sourceRoot = path.resolve(process.argv[2] || path.join(__dirname, '..', 'native_outputs_20260921'));
const outputRoot = path.resolve(process.argv[3] || __dirname);
fs.mkdirSync(outputRoot, {recursive: true});

const maps = [
  {id: 'park', center: [103.9509773, 200.7821655], height: 24},
  {id: 'garden', center: [63, -18], height: 24},
];
const imageWidth = 1280;
const imageHeight = 900;

function ratio(numerator, denominator) {
  return denominator === 0 ? null : numerator / denominator;
}

function readPcdHeader(buffer, file) {
  const marker = /\nDATA\s+binary\s*\r?\n/i;
  const head = buffer.subarray(0, Math.min(buffer.length, 1024 * 1024)).toString('latin1');
  const match = marker.exec(head);
  assert(match, `只支持 binary PCD：${file}`);
  const header = head.slice(0, match.index + match[0].length);
  const values = {};
  for (const line of header.split(/\r?\n/)) {
    const fields = line.trim().split(/\s+/);
    if (fields.length >= 2) values[fields[0].toUpperCase()] = fields.slice(1);
  }
  assert.equal(values.DATA?.[0]?.toLowerCase(), 'binary', `PCD 数据段不是 binary：${file}`);
  const fields = values.FIELDS || [];
  const sizes = (values.SIZE || []).map(Number);
  const types = values.TYPE || [];
  const counts = (values.COUNT || fields.map(() => '1')).map(Number);
  assert(fields.length && fields.length === sizes.length && fields.length === types.length &&
         fields.length === counts.length, `PCD 字段描述无效：${file}`);
  let stride = 0;
  const offsets = new Map();
  for (let index = 0; index < fields.length; ++index) {
    offsets.set(fields[index], {offset: stride, size: sizes[index], type: types[index], count: counts[index]});
    stride += sizes[index] * counts[index];
  }
  const points = Number((values.POINTS || values.WIDTH || ['0'])[0]);
  assert(Number.isInteger(points) && points >= 0, `PCD 点数无效：${file}`);
  const dataOffset = Buffer.byteLength(head.slice(0, match.index + match[0].length), 'latin1');
  assert.equal(dataOffset + points * stride, buffer.length, `PCD 二进制长度不匹配：${file}`);
  for (const field of ['x', 'y', 'z']) {
    const item = offsets.get(field);
    assert(item && item.type === 'F' && item.size === 4 && item.count === 1, `PCD 缺少 float32 ${field}：${file}`);
  }
  return {points, dataOffset, stride, offsets};
}

function forEachPcdXyz(file, visitor) {
  const buffer = fs.readFileSync(file);
  const header = readPcdHeader(buffer, file);
  const xOffset = header.offsets.get('x').offset;
  const yOffset = header.offsets.get('y').offset;
  const zOffset = header.offsets.get('z').offset;
  for (let index = 0, offset = header.dataOffset; index < header.points; ++index, offset += header.stride) {
    visitor(buffer.readFloatLE(offset + xOffset), buffer.readFloatLE(offset + yOffset),
            buffer.readFloatLE(offset + zOffset), index);
  }
  return header.points;
}

function readPngDimensions(file) {
  const bytes = fs.readFileSync(file);
  assert.equal(bytes.subarray(1, 4).toString('ascii'), 'PNG', `不是 PNG：${file}`);
  return {width: bytes.readUInt32BE(16), height: bytes.readUInt32BE(20)};
}

// 依据第三方源码而非假定行列方向：
// GridMapMath.cpp 155-171 将地图坐标转换到 buffer 顺序，startIndex 在 setGeometry 后为零。
// 因此 index=(trunc((maxX-x)/res), trunc((maxY-y)/res))；矩阵是 Eigen 列主序 offset=x+sizeX*y。
function makeGridIndex(geometry) {
  const maxX = geometry.position_x + geometry.length_x / 2;
  const minX = geometry.position_x - geometry.length_x / 2;
  const maxY = geometry.position_y + geometry.length_y / 2;
  const minY = geometry.position_y - geometry.length_y / 2;
  const {size_x: sizeX, size_y: sizeY, resolution} = geometry;
  assert(sizeX > 0 && sizeY > 0 && resolution > 0, 'grid_map 几何无效');
  return {
    sizeX, sizeY, resolution, minX, maxX, minY, maxY,
    index(x, y) {
      // 与 checkIfPositionWithinMap 相同：下边界开、上边界闭。
      if (!(x > minX && x <= maxX && y > minY && y <= maxY)) return -1;
      const ix = Math.trunc((maxX - x) / resolution);
      const iy = Math.trunc((maxY - y) / resolution);
      return ix >= 0 && iy >= 0 && ix < sizeX && iy < sizeY ? ix + sizeX * iy : -1;
    },
    cellCenter(cell) {
      const ix = cell % sizeX;
      const iy = Math.trunc(cell / sizeX);
      return [maxX - (ix + .5) * resolution, maxY - (iy + .5) * resolution];
    },
  };
}

function componentSummary(flags, sizeX, sizeY, allowed) {
  let count = 0;
  for (let cell = 0; cell < flags.length; ++cell) if (flags[cell] && (!allowed || allowed[cell])) ++count;
  if (count === 0) return {cells: 0, components: 0, largest_component_cells: 0, largest_component_share: null};
  const visited = new Uint8Array(flags.length);
  const queue = new Int32Array(count);
  const run = diagonal => {
    let components = 0;
    let largest = 0;
    const offsets = diagonal
      ? [[-1, -1], [0, -1], [1, -1], [-1, 0], [1, 0], [-1, 1], [0, 1], [1, 1]]
      : [[0, -1], [-1, 0], [1, 0], [0, 1]];
    for (let seed = 0; seed < flags.length; ++seed) {
      if (!flags[seed] || (allowed && !allowed[seed]) || visited[seed]) continue;
      ++components;
      let head = 0;
      let tail = 0;
      queue[tail++] = seed;
      visited[seed] = 1;
      while (head < tail) {
        const cell = queue[head++];
        const x = cell % sizeX;
        const y = Math.trunc(cell / sizeX);
        for (const [dx, dy] of offsets) {
          const nx = x + dx;
          const ny = y + dy;
          if (nx < 0 || ny < 0 || nx >= sizeX || ny >= sizeY) continue;
          const neighbour = nx + sizeX * ny;
          if (flags[neighbour] && (!allowed || allowed[neighbour]) && !visited[neighbour]) {
            visited[neighbour] = 1;
            queue[tail++] = neighbour;
          }
        }
      }
      largest = Math.max(largest, tail);
    }
    return {components, largest_component_cells: largest, largest_component_share: ratio(largest, count)};
  };
  const four = run(false);
  visited.fill(0);
  const eight = run(true);
  return {cells: count, four_neighbour: four, eight_neighbour: eight};
}

function subsetMetrics(pointCount, elevation, csfGround, sizeX, sizeY, allowed) {
  let occupied = 0;
  let eligible = 0;
  let valid = 0;
  let validOnOccupied = 0;
  let validOnEligible = 0;
  let csfObserved = 0;
  let csfOnOccupied = 0;
  let csfOnEligible = 0;
  let joint = 0;
  for (let cell = 0; cell < pointCount.length; ++cell) {
    if (allowed && !allowed[cell]) continue;
    const hasPoint = pointCount[cell] !== 0;
    const isEligible = pointCount[cell] >= 4;
    const isValid = elevation[cell] !== 0;
    const hasCsf = csfGround[cell] !== 0;
    if (hasPoint) ++occupied;
    if (isEligible) ++eligible;
    if (isValid) {
      ++valid;
      if (hasPoint) ++validOnOccupied;
      if (isEligible) ++validOnEligible;
    }
    if (hasCsf) {
      ++csfObserved;
      if (hasPoint) ++csfOnOccupied;
      if (isEligible) ++csfOnEligible;
    }
    if (isValid && hasCsf) ++joint;
  }
  return {
    denominator: {
      rectangle_cells: allowed ? componentSummary(allowed, sizeX, sizeY).cells : pointCount.length,
      raw_occupied_cells: occupied,
      raw_eligible_cells_ge_4_points: eligible,
    },
    grid_map: {
      valid_elevation_cells: valid,
      valid_over_rectangle_auxiliary: ratio(valid, allowed ? componentSummary(allowed, sizeX, sizeY).cells : pointCount.length),
      valid_over_raw_occupied: ratio(validOnOccupied, occupied),
      valid_over_raw_eligible_ge_4: ratio(validOnEligible, eligible),
      valid_without_raw_occupied_cell: valid - validOnOccupied,
      connectivity: {
        four_neighbour: componentSummary(elevation, sizeX, sizeY, allowed).four_neighbour,
        eight_neighbour: componentSummary(elevation, sizeX, sizeY, allowed).eight_neighbour,
      },
    },
    csf_observation_proxy: {
      label: 'CSF 原生地面观测覆盖/连通代理；不是地面真值或准确率',
      ground_observed_cells: csfObserved,
      observed_over_raw_occupied: ratio(csfOnOccupied, occupied),
      observed_over_raw_eligible_ge_4: ratio(csfOnEligible, eligible),
      grid_valid_and_csf_observed_cells: joint,
      connectivity: {
        four_neighbour: componentSummary(csfGround, sizeX, sizeY, allowed).four_neighbour,
        eight_neighbour: componentSummary(csfGround, sizeX, sizeY, allowed).eight_neighbour,
      },
    },
  };
}

function evaluateMap(definition) {
  const gridDir = path.join(sourceRoot, `${definition.id}_grid_map`);
  const csfDir = path.join(sourceRoot, `${definition.id}_csf`);
  const gridMeta = JSON.parse(fs.readFileSync(path.join(gridDir, 'native_meta.json'), 'utf8'));
  const csfMeta = JSON.parse(fs.readFileSync(path.join(csfDir, 'native_meta.json'), 'utf8'));
  assert.equal(gridMeta.backend_id, 'grid_map');
  assert.equal(csfMeta.backend_id, 'csf');
  assert.equal(gridMeta.counts.raw, csfMeta.counts.raw, `${definition.id} 两种输出原始点数不一致`);
  const geometry = gridMeta.grid_map.geometry;
  const grid = makeGridIndex(geometry);
  const cells = grid.sizeX * grid.sizeY;
  assert.equal(cells, gridMeta.grid_map.elevation.count, `${definition.id} 高程矩阵尺寸不一致`);
  const pointCount = new Uint8Array(cells); // 仅计到4；足够判断官方 min_points_per_cell=4。
  let rawFinite = 0;
  let rawInside = 0;
  forEachPcdXyz(path.join(gridDir, 'native_raw.pcd'), (x, y, z) => {
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    ++rawFinite;
    const cell = grid.index(x, y);
    if (cell < 0) return;
    ++rawInside;
    if (pointCount[cell] < 4) ++pointCount[cell];
  });
  assert.equal(rawFinite, gridMeta.counts.finite_input, `${definition.id} 原始有限点计数不一致`);
  const elevationFile = fs.readFileSync(path.join(gridDir, gridMeta.grid_map.elevation.file));
  assert.equal(elevationFile.length, cells * 4, `${definition.id} elevation 字节数不一致`);
  const elevation = new Uint8Array(cells);
  let elevationValid = 0;
  for (let cell = 0, offset = 0; cell < cells; ++cell, offset += 4) {
    if (Number.isFinite(elevationFile.readFloatLE(offset))) {
      elevation[cell] = 1;
      ++elevationValid;
    }
  }
  assert.equal(elevationValid, gridMeta.counts.model, `${definition.id} 高程有效格与元数据不一致`);
  // 独立回投模型点：既验证 GridMapMath 的坐标方向，也验证 Eigen 列主序矩阵解释。
  const modelCells = new Uint8Array(cells);
  let modelFinite = 0;
  let modelInside = 0;
  let modelOnValidElevation = 0;
  let modelDuplicateCell = 0;
  forEachPcdXyz(path.join(gridDir, 'native_model.pcd'), (x, y, z) => {
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    ++modelFinite;
    const cell = grid.index(x, y);
    if (cell < 0) return;
    ++modelInside;
    if (elevation[cell]) ++modelOnValidElevation;
    if (modelCells[cell]) ++modelDuplicateCell;
    modelCells[cell] = 1;
  });
  const modelUnique = modelCells.reduce((total, value) => total + value, 0);
  assert.equal(modelFinite, gridMeta.counts.model, `${definition.id} 原生模型点数与元数据不一致`);
  assert.equal(modelInside, elevationValid, `${definition.id} 原生模型点投影未完整落入网格`);
  assert.equal(modelOnValidElevation, elevationValid, `${definition.id} 原生模型点与有效 elevation 格不一致`);
  assert.equal(modelDuplicateCell, 0, `${definition.id} 原生模型点投影重复格`);
  assert.equal(modelUnique, elevationValid, `${definition.id} 原生模型点投影未覆盖全部有效格`);
  const csfGround = new Uint8Array(cells);
  let csfFinite = 0;
  let csfInside = 0;
  forEachPcdXyz(path.join(csfDir, 'native_ground.pcd'), (x, y, z) => {
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    ++csfFinite;
    const cell = grid.index(x, y);
    if (cell < 0) return;
    ++csfInside;
    csfGround[cell] = 1;
  });
  assert.equal(csfFinite, csfMeta.counts.ground, `${definition.id} CSF 地面点计数不一致`);
  const roiWidth = definition.height * imageWidth / imageHeight;
  const roi = {
    center_x: definition.center[0], center_y: definition.center[1], height_m: definition.height,
    width_m: roiWidth, image_width_px: imageWidth, image_height_px: imageHeight,
    bounds: {min_x: definition.center[0] - roiWidth / 2, max_x: definition.center[0] + roiWidth / 2,
             min_y: definition.center[1] - definition.height / 2, max_y: definition.center[1] + definition.height / 2},
  };
  const roiCells = new Uint8Array(cells);
  for (let cell = 0; cell < cells; ++cell) {
    const [x, y] = grid.cellCenter(cell);
    if (x >= roi.bounds.min_x && x <= roi.bounds.max_x && y >= roi.bounds.min_y && y <= roi.bounds.max_y) roiCells[cell] = 1;
  }
  const imageNames = ['raw_roi.png', 'terrain_roi.png'];
  const csfImageNames = ['raw_roi.png', 'terrain_roi.png', 'segmentation_roi.png', 'ground_roi.png', 'obstacles_roi.png'];
  for (const name of imageNames) {
    const dimensions = readPngDimensions(path.join(gridDir, name));
    assert.deepEqual(dimensions, {width: imageWidth, height: imageHeight}, `${definition.id} grid ROI 截图尺寸错误`);
  }
  for (const name of csfImageNames) {
    const dimensions = readPngDimensions(path.join(csfDir, name));
    assert.deepEqual(dimensions, {width: imageWidth, height: imageHeight}, `${definition.id} CSF ROI 截图尺寸错误`);
  }
  const metric = subsetMetrics(pointCount, elevation, csfGround, grid.sizeX, grid.sizeY, null);
  const roiMetric = subsetMetrics(pointCount, elevation, csfGround, grid.sizeX, grid.sizeY, roiCells);
  return {
    map: definition.id,
    sources: {grid_map: path.relative(outputRoot, gridDir).replaceAll('\\', '/'), csf: path.relative(outputRoot, csfDir).replaceAll('\\', '/')},
    index_contract: {
      source: 'native_nav/third_party/grid_map/src/GridMapMath.cpp:155-171, 518-533；setGeometry 后 startIndex=0',
      position_to_matrix_index: 'ix=trunc((position_x+length_x/2-x)/resolution), iy=trunc((position_y+length_y/2-y)/resolution)',
      matrix_layout: 'Eigen column-major, offset=ix+size_x*iy',
      boundary: 'x/y 下边界开、上边界闭，与 checkIfPositionWithinMap 一致',
    },
    geometry,
    raw_points: {finite: rawFinite, inside_grid_geometry: rawInside, outside_grid_geometry: rawFinite - rawInside},
    grid_model_projection_check: {
      model_finite_points: modelFinite,
      inside_grid_geometry: modelInside,
      on_valid_elevation_cells: modelOnValidElevation,
      duplicate_projected_cells: modelDuplicateCell,
      unique_projected_cells: modelUnique,
      result: 'passed',
    },
    csf_ground_points: {finite: csfFinite, inside_grid_geometry: csfInside, outside_grid_geometry: csfFinite - csfInside},
    full_map: metric,
    roi: {
      ...roi,
      mask_rule: '以原生 grid_map 格心落入 ROI 边界为准；分母仍是这些格中原始点实际落格数与>=4点格数。',
      metrics: roiMetric,
      evidence: {
        grid_raw: path.relative(outputRoot, path.join(gridDir, 'raw_roi.png')).replaceAll('\\', '/'),
        grid_terrain: path.relative(outputRoot, path.join(gridDir, 'terrain_roi.png')).replaceAll('\\', '/'),
        csf_raw: path.relative(outputRoot, path.join(csfDir, 'raw_roi.png')).replaceAll('\\', '/'),
        csf_ground: path.relative(outputRoot, path.join(csfDir, 'ground_roi.png')).replaceAll('\\', '/'),
      },
    },
  };
}

function percent(value) { return value === null ? '无分母' : `${(value * 100).toFixed(2)}%`; }

function writeConclusion(result) {
  const lines = [
    '# 原生输出定量核查（2026-09-22）',
    '',
    '本结果只读取 `native_outputs_20260921`：grid_map 使用原生 elevation 矩阵，CSF 使用原生 ground 点。未调用项目去噪、局部平面、补全或 CostmapAdapter。CSF 不是地面真值，所有 CSF 数字仅表示观测覆盖和栅格连通代理。',
    '',
    '主要分母是原始点实际落入原生 grid_map 几何的占据格，以及其中不少于 4 点的格；矩形总格数只作辅助。ROI 使用既有 1280×900 截图同一相机中心，视野高 24 m，宽 34.1333 m。',
    '',
  ];
  for (const item of result.maps) {
    const full = item.full_map;
    const roi = item.roi.metrics;
    lines.push(`## ${item.map}`, '');
    lines.push(`- 全图：原始占据格 ${full.denominator.raw_occupied_cells.toLocaleString()}，>=4 点格 ${full.denominator.raw_eligible_cells_ge_4_points.toLocaleString()}，原生有效高程格 ${full.grid_map.valid_elevation_cells.toLocaleString()}。有效高程/原始占据 ${percent(full.grid_map.valid_over_raw_occupied)}；有效高程/>=4 点格 ${percent(full.grid_map.valid_over_raw_eligible_ge_4)}。`);
    lines.push(`- 全图连通：grid_map 最大 4 邻域分量占有效格 ${percent(full.grid_map.connectivity.four_neighbour.largest_component_share)}，8 邻域 ${percent(full.grid_map.connectivity.eight_neighbour.largest_component_share)}；CSF 原生地面观测格/原始占据 ${percent(full.csf_observation_proxy.observed_over_raw_occupied)}，最大 4 邻域分量占 CSF 观测格 ${percent(full.csf_observation_proxy.connectivity.four_neighbour.largest_component_share)}。`);
    lines.push(`- ROI：原始占据格 ${roi.denominator.raw_occupied_cells.toLocaleString()}，>=4 点格 ${roi.denominator.raw_eligible_cells_ge_4_points.toLocaleString()}，有效高程格 ${roi.grid_map.valid_elevation_cells.toLocaleString()}。有效高程/原始占据 ${percent(roi.grid_map.valid_over_raw_occupied)}；CSF 观测格/原始占据 ${percent(roi.csf_observation_proxy.observed_over_raw_occupied)}。`,'');
  }
  lines.push('## 边界', '', '- grid_map 的有效 elevation 是“每格聚类后所选高度”，不是完整地面分割标签；低覆盖可来自官方 0.1 m 格内点数/聚类门槛，不可据此直接判定算法准确率。', '- CSF 与 grid_map 参数、模型类型和支持条件不同；它们的同格覆盖只反映两种原生输出在共同 0.1 m 网格上的观测重叠，不能代表 Precision、Recall 或地面真值。', '- 有效格连通只测离散栅格几何连续性，不等价于车辆可通行性、坡度合格或无障碍。');
  fs.writeFileSync(path.join(outputRoot, '结论.md'), lines.join('\n') + '\n', 'utf8');
}

function writeRoiHtml(result) {
  const cards = result.maps.map(item => {
    const ev = item.roi.evidence;
    return `<section><h2>${item.map}：中心 (${item.roi.center_x}, ${item.roi.center_y})，高 ${item.roi.height_m} m，1280×900</h2><div><figure><figcaption>grid_map 原始点</figcaption><img src="${ev.grid_raw}"></figure><figure><figcaption>grid_map 原生高程</figcaption><img src="${ev.grid_terrain}"></figure><figure><figcaption>CSF 原始点</figcaption><img src="${ev.csf_raw}"></figure><figure><figcaption>CSF 原生地面点</figcaption><img src="${ev.csf_ground}"></figure></div></section>`;
  }).join('\n');
  const html = `<!doctype html><meta charset="utf-8"><title>原生输出同ROI核查</title><style>body{margin:24px;background:#151b24;color:#e7edf5;font:16px sans-serif}section{margin:28px 0;border-top:1px solid #415064}div{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:14px}figure{margin:0}img{width:100%;border:1px solid #506078}figcaption{padding:6px 0}</style><h1>原生输出同 ROI 核查</h1><p>既有原生输出截图；只显示第三方原生阶段，不含代价地图。</p>${cards}`;
  fs.writeFileSync(path.join(outputRoot, '同ROI核查.html'), html, 'utf8');
}

const result = {
  schema_version: 1,
  purpose: '原生 grid_map 与 CSF 输出的覆盖和连通性定量核查；不构成地面准确率或车辆可通行性结论。',
  generated_at: new Date().toISOString(),
  source_root: sourceRoot,
  definitions: {
    grid_valid_coverage: '有效 elevation 格 / 原始点实际落格；另报 / >=4点格。>=4与上游 min_points_per_cell 相同。',
    connectivity: '在有效 elevation 格或 CSF 原生地面观测格上计算 4/8 邻接最大连通分量占本层格数比例。',
    csf_proxy: 'CSF 原生 ground 点投影到同一 grid_map 几何；只作观测覆盖与连通代理，不作为真值。',
  },
  maps: maps.map(evaluateMap),
};
fs.writeFileSync(path.join(outputRoot, 'native_evaluation.json'), JSON.stringify(result, null, 2) + '\n', 'utf8');
writeConclusion(result);
writeRoiHtml(result);
console.log(`已生成：${path.join(outputRoot, 'native_evaluation.json')}`);
