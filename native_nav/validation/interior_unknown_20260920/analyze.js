// 只读真实地图诊断，不更改代价地图或点云。
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const source = process.argv[2] || 'C:/Windows/TEMP/pcdnav-N7yHUY';
const out = __dirname;
const meta = JSON.parse(fs.readFileSync(path.join(source, 'meta.json')));
const [region, lethal, occupied, pending, layers, ceilingKnown] =
  ['region', 'lethal', 'occupied', 'unclassified', 'layer_mask', 'ceiling_known']
    .map(name => fs.readFileSync(path.join(source, name + '.raw')));
const { rows, cols, resolution: res, origin_x: ox, origin_y: oy, ground_z: ground, ceiling_z: ceiling } = meta;
const size = rows * cols;
assert.equal(meta.schema_version, 2);
assert(Number.isSafeInteger(rows) && rows > 0 && Number.isSafeInteger(cols) && cols > 0);
for (const values of [region, lethal, occupied, pending, layers, ceilingKnown, ground, ceiling]) assert.equal(values.length, size);
assert.equal(meta.vehicle_height, 1.5); assert.equal(meta.headroom, .5);
const pure = new Uint8Array(size);
const totals = { cells: size, supported: 0, unsupported_empty: 0, unsupported_occupied: 0,
  occupied: 0, pending_occupied: 0, pending_supported: 0, pending_unsupported: 0,
  unknown_layer: 0, unknown_ceiling: 0, supported_unknown_ceiling: 0 };
const isFree = i => ground[i] !== null && !lethal[i] && ![1, 2, 5, 6].includes(region[i]);
for (let i = 0; i < size; i++) {
  if (ground[i] !== null) totals.supported++;
  else if (!occupied[i]) {
    assert(!pending[i] && !(layers[i] & 142), '无占据未知格不得带实体图层');
    totals.unsupported_empty++; pure[i] = 1;
  }
  else totals.unsupported_occupied++;
  if (occupied[i]) totals.occupied++;
  if (pending[i]) { totals.pending_occupied++; totals[ground[i] === null ? 'pending_unsupported' : 'pending_supported']++; }
  if (layers[i] & 32) totals.unknown_layer++;
  if (!ceilingKnown[i]) { totals.unknown_ceiling++; if (ground[i] !== null) totals.supported_unknown_ceiling++; }
}
const directions = [[-1, 0], [1, 0], [0, -1], [0, 1], [-1, -1], [-1, 1], [1, -1], [1, 1]];
const buckets = n => n === 1 ? '1' : n <= 4 ? '2-4' : n <= 9 ? '5-9' : n <= 25 ? '10-25' : n <= 100 ? '26-100' : n <= 1000 ? '101-1000' : '>1000';
const xy = i => [ox + (i % cols + .5) * res, oy + (Math.floor(i / cols) + .5) * res];
function planeResidual(indices) {
  if (indices.length < 3) return null;
  const points = indices.map(i => [...xy(i), ground[i]]);
  const center = points.reduce((s, p) => s.map((v, i) => v + p[i] / points.length), [0, 0, 0]);
  let xx = 0, yy = 0, xyv = 0, xz = 0, yz = 0;
  for (const p of points) {
    const [x, y, z] = p.map((v, i) => v - center[i]);
    xx += x * x; yy += y * y; xyv += x * y; xz += x * z; yz += y * z;
  }
  const determinant = xx * yy - xyv * xyv;
  if (determinant < 1e-10) return null;
  const a = (xz * yy - yz * xyv) / determinant;
  const b = (yz * xx - xz * xyv) / determinant;
  const residuals = points.map(p => Math.abs(p[2] - center[2] - a * (p[0] - center[0]) - b * (p[1] - center[1]))).sort((a, b) => a - b);
  return { slope: Math.hypot(a, b), max: residuals.at(-1), p95: residuals[Math.floor((residuals.length - 1) * .95)],
    rms: Math.sqrt(residuals.reduce((s, v) => s + v * v, 0) / residuals.length) };
}
function components(connectivity) {
  const labels = new Int32Array(size); labels.fill(-1);
  const queue = new Int32Array(size), parts = [];
  const dirs = directions.slice(0, connectivity);
  for (let seed = 0; seed < size; seed++) {
    if (!pure[seed] || labels[seed] !== -1) continue;
    let head = 0, tail = 1, border = false;
    let rmin = rows, rmax = 0, cmin = cols, cmax = 0;
    const id = parts.length, boundary = new Set(); queue[0] = seed; labels[seed] = id;
    while (head < tail) {
      const cell = queue[head++], r = Math.floor(cell / cols), c = cell % cols;
      rmin = Math.min(rmin, r); rmax = Math.max(rmax, r); cmin = Math.min(cmin, c); cmax = Math.max(cmax, c);
      if (!r || !c || r === rows - 1 || c === cols - 1) border = true;
      for (const [dr, dc] of dirs) {
        const nr = r + dr, nc = c + dc;
        if (nr < 0 || nc < 0 || nr >= rows || nc >= cols) continue;
        const j = nr * cols + nc;
        if (pure[j]) { if (labels[j] < 0) { labels[j] = id; queue[tail++] = j; } }
        else boundary.add(j);
      }
    }
    const ring = [...boundary], freeRing = ring.filter(isFree), groundRing = ring.filter(i => ground[i] !== null);
    const part = { id, cells: tail, area_m2: tail * res * res, touches_grid_boundary: border,
      box: [rmin, cmin, rmax, cmax], extent_m: [(cmax - cmin + 1) * res, (rmax - rmin + 1) * res],
      boundary_cells: ring.length, boundary_free: freeRing.length,
      boundary_occupied: ring.filter(i => occupied[i]).length,
      boundary_entity_layers: ring.filter(i => pending[i] || (layers[i] & 142)).length,
      boundary_pending: ring.filter(i => pending[i]).length,
      boundary_ground: groundRing.length, free_boundary_ratio: ring.length ? freeRing.length / ring.length : 0,
      plane: !border && tail <= 100 ? planeResidual(freeRing) : null };
    parts.push(part);
  }
  const distribution = {};
  for (const p of parts) {
    const key = (p.touches_grid_boundary ? 'edge:' : 'enclosed:') + buckets(p.cells);
    distribution[key] ||= { components: 0, cells: 0, area_m2: 0 };
    const d = distribution[key]; d.components++; d.cells += p.cells; d.area_m2 += p.area_m2;
  }
  const limits = [1, 4, 9, 16, 25, 100].map(limit => {
    const small = parts.filter(p => !p.touches_grid_boundary && p.cells <= limit);
    const bounded = small.filter(p => p.extent_m.every(v => v <= 1));
    const supported = bounded.filter(p => p.free_boundary_ratio === 1 && p.boundary_occupied === 0 && p.boundary_entity_layers === 0);
    const planar = supported.filter(p => p.plane && p.plane.max <= .06 && p.plane.slope <= .426);
    return { max_cells: limit, enclosed_components: small.length, enclosed_cells: small.reduce((s, p) => s + p.cells, 0),
      max_extent_m: 1, within_extent_components: bounded.length, within_extent_cells: bounded.reduce((s, p) => s + p.cells, 0),
      all_free_no_entity_components: supported.length, all_free_no_entity_cells: supported.reduce((s, p) => s + p.cells, 0),
      planar_components: planar.length, planar_cells: planar.reduce((s, p) => s + p.cells, 0) };
  });
  return { labels, parts, summary: { connectivity, component_count: parts.length, distribution, limits,
    largest_enclosed: parts.filter(p => !p.touches_grid_boundary).sort((a, b) => b.cells - a.cells).slice(0, 15) } };
}
const four = components(4), eight = components(8);
function describe(i, vehicleTop) {
  return { row: Math.floor(i / cols), col: i % cols, xy: xy(i), region: region[i], layer_mask: layers[i],
    ground: ground[i], occupied: !!occupied[i], pending: !!pending[i], ceiling_known: ceilingKnown[i],
    low: !!(layers[i] & 4), body: !!(layers[i] & 2), missing_ground: ground[i] === null,
    unknown_ceiling: !ceilingKnown[i], insufficient_ceiling: ceilingKnown[i] === 2 && vehicleTop !== null && ceiling[i] < vehicleTop - 1e-9,
    unknown_component4: pure[i] ? four.parts[four.labels[i]] : null,
    unknown_component8: pure[i] ? eight.parts[eight.labels[i]] : null };
}
function footprint(p) {
  const cs = Math.cos(p.yaw), sn = Math.sin(p.yaw), hl = 1.2, hw = .7, ch = res / 2;
  const ex = Math.abs(cs) * hl + Math.abs(sn) * hw, ey = Math.abs(sn) * hl + Math.abs(cs) * hw;
  const axis = ch * (Math.abs(cs) + Math.abs(sn));
  const center = Math.floor((p.y - oy) / res) * cols + Math.floor((p.x - ox) / res);
  const top = ground[center] === null ? null : ground[center] + 2;
  const blocked = [], touched = [];
  for (let r = Math.floor((p.y - ey - oy) / res); r <= Math.floor((p.y + ey - oy) / res); r++) {
    for (let c = Math.floor((p.x - ex - ox) / res); c <= Math.floor((p.x + ex - ox) / res); c++) {
      const i = r * cols + c, [x, y] = xy(i), dx = x - p.x, dy = y - p.y;
      if (Math.abs(dx) > ex + ch || Math.abs(dy) > ey + ch || Math.abs(dx * cs + dy * sn) > hl + axis || Math.abs(-dx * sn + dy * cs) > hw + axis) continue;
      touched.push(i);
      if (!isFree(i) || !ceilingKnown[i] || (ceilingKnown[i] === 2 && top !== null && ceiling[i] < top - 1e-9)) blocked.push(describe(i, top));
    }
  }
  return { pose: p, center_ground_missing: top === null, touched_cells: touched.length, blocked,
    counts: { blocked: blocked.length, low: blocked.filter(c => c.low).length, body: blocked.filter(c => c.body).length,
      missing_ground: blocked.filter(c => c.missing_ground).length, empty_unknown: blocked.filter(c => c.missing_ground && !c.occupied).length,
      pending: blocked.filter(c => c.pending).length, unknown_ceiling: blocked.filter(c => c.unknown_ceiling).length,
      insufficient_ceiling: blocked.filter(c => c.insufficient_ceiling).length } };
}
const verified = JSON.parse(fs.readFileSync(path.join(__dirname, '../garden_waypoints_20260920/session_verified/session_check.json')));
const poses = verified.user_checks.slice(0, 3).map((c, i) => ({ waypoint: i + 1, requested: footprint(c.requested), accepted: footprint(c.accepted) }));
poses.forEach((p, i) => {
  assert.deepEqual(p.requested.blocked.map(c => [c.row, c.col]), verified.user_checks[i].blocked_cells, '本case原足迹应与原生逐格结果一致');
  assert.equal(p.accepted.counts.blocked, 0);
});
const start = verified.user_checks[0].requested, goal = verified.user_checks[1].requested;
const length = Math.hypot(goal.x - start.x, goal.y - start.y), yaw = Math.atan2(goal.y - start.y, goal.x - start.x);
const samples = [], corridor = new Map();
for (let step = 0; step <= Math.ceil(length / .1); step++) {
  const d = Math.min(length, step * .1);
  const fp = footprint({ x: start.x + d / length * (goal.x - start.x), y: start.y + d / length * (goal.y - start.y), yaw });
  samples.push({ distance: d, counts: fp.counts, center_ground_missing: fp.center_ground_missing });
  fp.blocked.forEach(cell => corridor.set(cell.row * cols + cell.col, cell));
}
const corridorCells = [...corridor.values()];
const corridorSummary = { kind: 'requested_straight_corridor', note: '用户原始首段端点间的直线车体扫掠，含精确末端，不代表Hybrid搜索得到的路线。',
  length_m: length, samples: samples.length, blocked_samples: samples.filter(s => s.counts.blocked).length,
  center_ground_missing_samples: samples.filter(s => s.center_ground_missing).length,
  unique_blocked: corridorCells.length, low: corridorCells.filter(c => c.low).length, body: corridorCells.filter(c => c.body).length,
  empty_unknown: corridorCells.filter(c => c.missing_ground && !c.occupied).length, missing_ground: corridorCells.filter(c => c.missing_ground).length,
  pending: corridorCells.filter(c => c.pending).length, unknown_ceiling: corridorCells.filter(c => c.unknown_ceiling).length,
  empty_unknown_eight_enclosed: corridorCells.filter(c => c.unknown_component8 && !c.unknown_component8.touches_grid_boundary).length };
const report = { source, grid: { rows, cols, res, ox, oy }, totals, four: four.summary, eight: eight.summary,
  evaluation_only: { boundary_fit_residual_m: .06, diagnostic_slope_limit: .426,
    max_extent_m: 1, footprint_case: { length: 2, width: 1, margin: .2, height: 1.5, headroom: .5 },
    scope: '仅适用于当前garden案例的2.4×1.4m足迹；前三个原始位姿的阻挡格已与原生逐格一致性断言。不是通用完整规划器。',
    note: '边界最小二乘面仅用于候选评估；不表示产品增加地形坡度限制。实际恢复应使用已有局部面在目标XY核对高度残差，并单独保存净空推断来源。' },
  footprints: poses, first_segment: { summary: corridorSummary, samples, cells: corridorCells } };
fs.writeFileSync(path.join(out, 'analysis.json'), JSON.stringify(report, null, 2));
fs.writeFileSync(path.join(out, 'components8.json'), JSON.stringify(eight.parts, null, 2));
const roi = [64, -9, 81, 3], scale = 52, width = (roi[2] - roi[0]) * scale, height = (roi[3] - roi[1]) * scale;
const sx = x => (x - roi[0]) * scale, sy = y => (roi[3] - y) * scale;
let svg = `<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${height + 48}" viewBox="0 0 ${width} ${height + 48}"><rect width="100%" height="100%" fill="#111827"/>`;
for (let r = Math.floor((roi[1] - oy) / res); r <= Math.floor((roi[3] - oy) / res); r++) {
  for (let c = Math.floor((roi[0] - ox) / res); c <= Math.floor((roi[2] - ox) / res); c++) {
    const i = r * cols + c, [x, y] = xy(i);
    let color = ['#3fba7d', '#fa5555', '#f8ad35', '#b663e5', '#c7b56b', '#293444', '#dd8044', '#bbc5ce'][region[i]];
    if (pure[i] && !eight.parts[eight.labels[i]].touches_grid_boundary) color = '#50b9ee';
    svg += `<rect x="${sx(x - res / 2)}" y="${sy(y + res / 2)}" width="${res * scale + .1}" height="${res * scale + .1}" fill="${color}"/>`;
  }
}
svg += `<path d="M${sx(start.x)},${sy(start.y)} L${sx(goal.x)},${sy(goal.y)}" stroke="#fff" stroke-width="2" stroke-dasharray="5 4"/>`;
for (const [index, p] of poses.entries()) for (const kind of ['requested', 'accepted']) {
  const pose = p[kind].pose, cs = Math.cos(pose.yaw), sn = Math.sin(pose.yaw);
  const corners = [[1.2, .7], [1.2, -.7], [-1.2, -.7], [-1.2, .7]].map(([x, y]) => `${sx(pose.x + x * cs - y * sn)},${sy(pose.y + x * sn + y * cs)}`).join(' ');
  svg += `<polygon points="${corners}" stroke="${kind === 'requested' ? '#fce46b' : '#fff'}" fill="none" stroke-width="2" ${kind === 'requested' ? 'stroke-dasharray="4 3"' : ''}/>`;
  if (kind === 'requested') svg += `<text x="${sx(pose.x)}" y="${sy(pose.y)}" font-size="18" fill="white">${index + 1}</text>`;
}
svg += `<text x="8" y="${height + 24}" fill="white" font-family="sans-serif" font-size="14">绿色=可用地面 橙色=低障 红色=致命 灰色=已占据待定 蓝色=8邻域内部未知 暗色=边界连通未知</text></svg>`;
fs.writeFileSync(path.join(out, 'user_start_roi.svg'), svg);
const example = eight.parts.find(p => p.cells >= 5 && p.cells <= 9 && !p.touches_grid_boundary &&
  p.extent_m.every(v => v <= 1) && p.free_boundary_ratio === 1 && p.boundary_occupied === 0 && p.boundary_entity_layers === 0 &&
  p.plane?.max <= .06 && p.plane.slope <= .426);
const [r0, c0, r1, c1] = example.box;
const cellPixels = 48, pad = 4, plotX = 40, plotY = 120;
const imageWidth = Math.max(820, (c1 - c0 + 1 + 2 * pad) * cellPixels + 2 * plotX);
const imageHeight = (r1 - r0 + 1 + 2 * pad) * cellPixels + plotY + 100;
const centerXY = [ox + (c0 + c1 + 1) * res / 2, oy + (r0 + r1 + 1) * res / 2];
let holeSvg = `<svg xmlns="http://www.w3.org/2000/svg" width="${imageWidth}" height="${imageHeight}"><rect width="100%" height="100%" fill="#111827"/><g font-family="Microsoft YaHei,sans-serif" fill="white">`;
holeSvg += `<text x="24" y="32" font-size="21">真实 garden 地图：内部小缺口候选（尚未填补）</text>`;
holeSvg += `<text x="24" y="59" font-size="15">中心 (${centerXY[0].toFixed(3)}, ${centerXY[1].toFixed(3)}) m；${example.cells} 格 / ${example.area_m2.toFixed(2)} ㎡；每格 ${res} m</text>`;
holeSvg += `<text x="24" y="83" font-size="15">8 邻域边界 ${example.boundary_cells} 格全有可靠地面；边界拟合最大残差 ${(1000 * example.plane.max).toFixed(1)} mm</text>`;
holeSvg += `<text x="24" y="105" font-size="14">边界拟合 RMS ${(1000 * example.plane.rms).toFixed(1)} mm；坡度 ${(100 * example.plane.slope).toFixed(2)}%（诊断值，不是通行限坡）</text>`;
for (let r = r0 - pad; r <= r1 + pad; r++) for (let c = c0 - pad; c <= c1 + pad; c++) {
  const i = r * cols + c, x = plotX + (c - c0 + pad) * cellPixels, y = plotY + (r1 + pad - r) * cellPixels;
  const isHole = eight.labels[i] === example.id;
  const isRing = !isHole && directions.some(([dr, dc]) => eight.labels[(r + dr) * cols + c + dc] === example.id);
  const color = isHole ? '#32a8df' : isFree(i) ? '#247747' : '#f1a338';
  holeSvg += `<rect x="${x}" y="${y}" width="${cellPixels}" height="${cellPixels}" fill="${color}" stroke="${isRing ? '#e8fbe5' : '#365347'}" stroke-width="${isRing ? 2 : .5}"/>`;
  holeSvg += `<text x="${x + cellPixels / 2}" y="${y + cellPixels / 2 + 4}" text-anchor="middle" font-size="11">${isHole ? '未知' : ground[i] === null ? '无支撑' : ground[i].toFixed(3)}</text>`;
}
holeSvg += `<text x="24" y="${imageHeight - 65}" font-size="14">蓝色：待评估小缺口；绿色：已知地面（数字为 Z / m）；白框：拟合边界。</text>`;
holeSvg += `<text x="24" y="${imageHeight - 42}" font-size="14">仅候选评估，不已确认通行；孔内净空仍需标记为推断来源。</text>`;
holeSvg += `<text x="24" y="${imageHeight - 19}" font-size="14">产品恢复需用已有局部面在目标 XY 核对残差，保留实际坡面起伏。</text></g></svg>`;
fs.writeFileSync(path.join(out, 'small_hole_candidate.svg'), holeSvg);
fs.writeFileSync(path.join(out, 'small_hole_candidate.json'), JSON.stringify({ ...example, center_xy: centerXY, evaluation_only: report.evaluation_only }, null, 2));
console.log(JSON.stringify({ totals, four: four.summary, eight: eight.summary, footprints: poses.map(p => ({ waypoint: p.waypoint, requested: p.requested.counts, accepted: p.accepted.counts })), first_segment: corridorSummary }, null, 2));
