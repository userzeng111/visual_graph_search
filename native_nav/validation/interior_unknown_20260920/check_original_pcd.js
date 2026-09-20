// 读取原始二进制 PCD 全量点，核验示例孔洞；不使用可视化抽样 XYZ。
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const pcd = path.resolve(__dirname, '../../../PCD/maps/lio_garden_GlobalMap.pcd');
const source = 'C:/Windows/TEMP/pcdnav-N7yHUY';
const meta = JSON.parse(fs.readFileSync(path.join(source, 'meta.json')));
const occupied = fs.readFileSync(path.join(source, 'occupied.raw'));
const candidate = JSON.parse(fs.readFileSync(path.join(__dirname, 'small_hole_candidate.json')));
const raw = fs.readFileSync(pcd), headerText = raw.subarray(0, 4096).toString('latin1');
const marker = /^DATA binary\r?\n/m.exec(headerText);
if (!marker) throw new Error('本诊断仅接受已确认的 DATA binary 原始 PCD');
const offset = marker.index + marker[0].length, header = headerText.slice(0, offset);
const value = key => new RegExp('^' + key + '\\s+(.+)$', 'm').exec(header)[1].trim().split(/\s+/);
const fields = value('FIELDS'), types = value('TYPE'), sizes = value('SIZE').map(Number), counts = value('COUNT').map(Number);
if (fields.join(',') !== 'x,y,z,intensity' || types.some(v => v !== 'F') || sizes.some(v => v !== 4) || counts.some(v => v !== 1)) throw new Error('原始 PCD 布局不是预期的 float32 xyzi');
const points = Number(value('POINTS')[0]), stride = 16;
if (raw.length !== offset + points * stride) throw new Error('原始 PCD 二进制长度与点数不符');
const { rows, cols, resolution: res, origin_x: ox, origin_y: oy } = meta;
assert.equal(meta.schema_version, 2);
for (const layer of [occupied, meta.ground_z, meta.reference_ground_z]) assert.equal(layer.length, rows * cols);
const [r0, c0, r1, c1] = candidate.box;
const world = (r, c) => [ox + (c + .5) * res, oy + (r + .5) * res];
const holes = [];
for (let r = r0; r <= r1; r++) for (let c = c0; c <= c1; c++) {
  const index = r * cols + c;
  if (meta.ground_z[index] === null && !occupied[index]) holes.push({ row: r, col: c, xy: world(r, c), original: [] });
}
if (holes.length !== candidate.cells) throw new Error('原始候选孔洞格数已变化');
const roi = [], [cx, cy] = candidate.center_xy;
let finite = 0;
for (let i = 0; i < points; i++) {
  const start = offset + i * stride;
  const x = raw.readFloatLE(start), y = raw.readFloatLE(start + 4), z = raw.readFloatLE(start + 8);
  if (![x, y, z].every(Number.isFinite)) continue;
  finite++;
  if (Math.abs(x - cx) > 5 || Math.abs(y - cy) > 5) continue;
  const point = { index: i, x, y, z }; roi.push(point);
  const r = Math.floor((y - oy) / res), c = Math.floor((x - ox) / res);
  const hole = holes.find(h => h.row === r && h.col === c);
  if (hole) hole.original.push(point);
}
const ringIndices = new Set();
for (const hole of holes) for (let dr = -1; dr <= 1; dr++) for (let dc = -1; dc <= 1; dc++) {
  const index = (hole.row + dr) * cols + hole.col + dc;
  if (meta.ground_z[index] !== null) ringIndices.add(index);
}
const models = new Map();
for (const index of ringIndices) {
  const patchId = meta.ground_patch[index], surfaceId = meta.ground_surface[index], patch = meta.patches[patchId];
  const plane = surfaceId >= 0 ? patch.local_surface_grid.cells[surfaceId] : patch;
  if (!plane || ![plane.a, plane.b, plane.c].every(Number.isFinite)) throw new Error('边界已有地面源平面数据无效');
  const key = `${patchId}:${surfaceId}`;
  if (!models.has(key)) models.set(key, { patch: patchId, surface: surfaceId, a: plane.a, b: plane.b, c: plane.c, boundary_cells: [] });
  models.get(key).boundary_cells.push(index);
}
const height = (plane, x, y) => plane.a * x + plane.b * y + plane.c;
const rejectedLines = fs.readFileSync(path.join(source, 'stage_rejected.xyz'), 'utf8').trim().split(/\r?\n/);
const rejectedComplete = meta.rejected_points <= 150000 && rejectedLines.length === meta.rejected_points;
const rejectedPoints = rejectedComplete ? rejectedLines.map(line => line.split(/\s+/).map(Number)) : [];
function rawPointEvidence(point) {
  const neighbors = roi.filter(p => p.index !== point.index && Math.hypot(p.x - point.x, p.y - point.y, p.z - point.z) <= meta.noise_radius).length;
  const inCompleteRejected = rejectedComplete ? rejectedPoints.some(p => Math.hypot(p[0] - point.x, p[1] - point.y, p[2] - point.z) < 1e-6) : null;
  const patchId = meta.patches.findIndex(p => point.x >= p.x && point.x < p.x + p.size && point.y >= p.y && point.y < p.y + p.size);
  const patch = meta.patches[patchId], grid = patch.local_surface_grid;
  const surface = Math.floor((point.y - patch.y) / grid.resolution) * grid.cols + Math.floor((point.x - patch.x) / grid.resolution);
  const cell = Math.floor((point.y - oy) / res) * cols + Math.floor((point.x - ox) / res);
  return { ...point, original_neighbors_3d_excluding_self: neighbors,
    own_patch: patchId, own_surface: surface, own_surface_valid: grid.cells[surface] !== null,
    coarse_plane_residual: point.z - height(patch, point.x, point.y),
    cell_ground_z: meta.ground_z[cell], cell_reference_ground_z: meta.reference_ground_z[cell],
    would_pass_radius_filter: neighbors >= meta.noise_min_neighbors, found_in_complete_rejected_stage: inCompleteRejected,
    nearest_existing_model_abs_residual: Math.min(...[...models.values()].map(plane => Math.abs(point.z - height(plane, point.x, point.y)))) };
}
const result = holes.map(hole => {
  const [x, y] = hole.xy;
  let nearest = null, distance = Infinity;
  for (const point of roi) {
    const d = Math.hypot(point.x - x, point.y - y);
    if (d < distance) { distance = d; nearest = point; }
  }
  const predictions = [...models.values()].map(plane => ({ patch: plane.patch, surface: plane.surface,
    predicted_center_z: height(plane, x, y),
    nearest_original_signed_residual: nearest.z - height(plane, nearest.x, nearest.y),
    original_in_cell_residuals: hole.original.map(p => ({ index: p.index, residual: p.z - height(plane, p.x, p.y) })) }));
  const zs = hole.original.map(p => p.z);
  return { row: hole.row, col: hole.col, xy: hole.xy, original_point_count: hole.original.length,
    original_points: hole.original.map(rawPointEvidence),
    original_z_min: zs.length ? Math.min(...zs) : null, original_z_max: zs.length ? Math.max(...zs) : null,
    nearest_original_xy_distance: distance, nearest_original: rawPointEvidence(nearest),
    original_points_within_support_radius: roi.filter(p => Math.hypot(p.x - x, p.y - y) <= meta.ground_support_radius).length,
    model_prediction_range: [Math.min(...predictions.map(p => p.predicted_center_z)), Math.max(...predictions.map(p => p.predicted_center_z))], predictions };
});
const report = { source_pcd: pcd, source_map: source, total_original_points: points, finite_original_points: finite,
  pcd_data_offset: offset, record_bytes: stride, roi_half_width_m: 5, roi_original_points: roi.length,
  support_radius: meta.ground_support_radius, candidate_cells: result,
  noise_radius: meta.noise_radius, noise_min_neighbors: meta.noise_min_neighbors,
  rejected_stage_complete: rejectedComplete, rejected_stage_points: rejectedLines.length,
  summary: { truly_empty_original_cells: result.filter(r => r.original_point_count === 0).length,
    cells_with_only_noise_rejected_points: result.filter(r => r.original_point_count && r.original_points.every(p => p.found_in_complete_rejected_stage)).length,
    cells_with_retained_points_but_no_ground: result.filter(r => r.original_points.some(p => !p.found_in_complete_rejected_stage)).length },
  existing_neighbor_models: [...models.values()],
  note: '所有计数来自原始 PCD 全量二进制遍历。预测模型来自已导出的真实地面 ground_patch/ground_surface，不是另拟合的全局平面。孔内无点只能证明原始点云在该栅格没有记录，不能证明物理空间可通行；孔内有点但无支撑时需继续核查去噪/地面分类，不能从抽样XYZ断言被哪一步剔除。' };
fs.writeFileSync(path.join(__dirname, 'original_pcd_check.json'), JSON.stringify(report, null, 2));
console.log(JSON.stringify({ source_pcd: pcd, points, finite, roi_points: roi.length, model_count: models.size,
  support_radius: meta.ground_support_radius, cells: result.map(r => ({ row: r.row, col: r.col, count: r.original_point_count,
    nearest_xy: r.nearest_original_xy_distance, inside_support: r.original_points_within_support_radius,
    z_range: [r.original_z_min, r.original_z_max], predicted_z: r.model_prediction_range,
    raw_points: r.original_points,
    nearest_residual_range: [Math.min(...r.predictions.map(p => p.nearest_original_signed_residual)), Math.max(...r.predictions.map(p => p.nearest_original_signed_residual))] })) }, null, 2));
