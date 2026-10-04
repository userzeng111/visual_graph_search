(() => {
  const api = globalThis.PcdNavMVC || (globalThis.PcdNavMVC = {});
  api.createView = ({ model, document = globalThis.document, window = globalThis.window } = {}) => {
    if (!model || !document) throw new Error('View需要Model和document');
    const pipeline = globalThis.PcdNavPipeline;
    if (!pipeline) throw new Error('缺少共享建图参数定义');
    const state = model.state;
    const $ = (id) => document.getElementById(id);
    const cvNav = $('cvNav'), ctxNav = cvNav.getContext('2d');
    const cvDbg = $('cvDbg');
    const handlers = {};
    const groundBackends = { local: '自实现局部平面', grid_map: 'grid_map 高程', csf: 'CSF 地面分离' };
    const settingValueIds = ['veh', 'radius', 'margin', 'planner', 'stageSel', 'vtkPointSize', 'roi',
      ...pipeline.fields.filter(field => field.type !== 'boolean').map(field => field.id)];
    const settingCheckIds = ['reverse', 'smooth', 'showCompletion',
      ...pipeline.fields.filter(field => field.type === 'boolean').map(field => field.id)];
    const settingDetailIds = [...pipeline.groups.filter(group => group.collapsible !== false)
      .map(group => `pipeline-stage-${group.id}`), 'vehicleSettings', 'inspectSettings', 'logPanel', 'vtkSettings'];
    let cachedRaster = null;
    let decodedVtkGeneration = null;
    let decodedVtkElapsedMs = null;
    let pendingVtkDecode = null;

    function makePipelineControls() {
      if (!$('pipelineSettings')) return;
      const fieldNodes = new Map();
      for (const group of pipeline.groups) {
        const root = group.id === 'performance' ? $('performanceSettings') : $('pipelineSettings');
        if (!root) continue;
        const collapsible = group.collapsible !== false;
        const details = document.createElement(collapsible ? 'details' : 'section');
        details.id = `pipeline-stage-${group.id}`;
        details.className = 'pipeline-stage';
        if (collapsible) {
          const summary = document.createElement('summary');
          summary.textContent = group.title;
          details.append(summary);
        }
        const body = document.createElement('div');
        body.className = 'settings';
        if (collapsible && group.description) {
          const description = document.createElement('div');
          description.className = 'hint stage-description';
          description.textContent = group.description;
          body.append(description);
        }
        const refinementSections = new Map();
        if (group.id === 'refinement') {
          for (const [id, title] of [['normalization', '4.1 · 近地点归一'], ['ghost_removal', '4.2 · 疑似残影剔除'], ['completion', '4.3 · 封闭小孔补全']]) {
            const section = document.createElement('fieldset');
            section.className = 'refinement-section';
            section.id = `refinement-${id}`;
            const legend = document.createElement('legend');
            legend.textContent = title;
            section.append(legend);
            const effective = document.createElement('div');
            effective.id = `refinement-effective-${id}`;
            effective.className = 'hint';
            section.append(effective);
            body.append(section);
            refinementSections.set(id, section);
          }
        }
        if (group.id === 'preprocess') {
          const roiField = document.createElement('div');
          roiField.className = 'pipeline-field';
          roiField.innerHTML = '<label for="roi">局部范围（可选 xmin,ymin,xmax,ymax）</label><input id="roi" placeholder="留空处理整张离线地图" /><span class="field-hint">改变范围后需要重新构建地图。</span>';
          body.append(roiField);
        }
        for (const field of pipeline.fields.filter(item => item.group === group.id)) {
          const wrapper = document.createElement('div');
          wrapper.className = field.type === 'boolean' ? 'pipeline-field pipeline-check' : 'pipeline-field';
          wrapper.dataset.pipelineField = field.id;
          if (field.backends) wrapper.dataset.backends = field.backends.join(',');
          if (field.enabledBy) wrapper.dataset.enabledBy = field.enabledBy;
          const input = document.createElement(field.type === 'select' ? 'select' : 'input');
          input.id = field.id;
          input.dataset.pipelineInput = field.id;
          if (field.type === 'boolean') {
            input.type = 'checkbox';
            input.checked = !!field.default;
          } else if (field.type === 'select') {
            for (const [value, label] of field.choices) {
              const option = document.createElement('option');
              option.value = value;
              option.textContent = label;
              input.append(option);
            }
            input.value = field.default;
          } else {
            input.type = 'number';
            input.value = String(field.default);
            input.min = String(field.min ?? 0);
            if (field.max !== undefined) input.max = String(field.max);
            input.step = String(field.step ?? (field.integer ? 1 : 'any'));
            input.inputMode = 'decimal';
          }
          const label = document.createElement('label');
          label.htmlFor = field.id;
          label.textContent = field.type === 'boolean' ? field.label : `${field.label}${field.unit ? `（${field.unit}）` : ''}`;
          if (field.type === 'boolean') {
            wrapper.append(input, label);
          } else {
            wrapper.append(label, input);
          }
          if (field.hint) {
            const hint = document.createElement('span');
            hint.className = 'field-hint';
            hint.textContent = field.hint;
            wrapper.append(hint);
          }
          const error = document.createElement('span');
          error.className = 'field-error';
          error.dataset.validationFor = field.id;
          error.hidden = true;
          wrapper.append(error);
          (field.id === 'groundBackend' ? $('mapAlgorithm') : refinementSections.get(field.section) || body).append(wrapper);
          fieldNodes.set(field.id, { field, input, wrapper, error });
        }
        details.append(body);
        root.append(details);
      }
      return fieldNodes;
    }
    const pipelineFieldNodes = makePipelineControls() || new Map();
function fitCanvas(cv) {
  const rect = cv.getBoundingClientRect();
  cv.width = Math.max(1, Math.floor(rect.width * (window.devicePixelRatio || 1)));
  cv.height = Math.max(1, Math.floor(rect.height * (window.devicePixelRatio || 1)));
}

function resizeAll() {
  fitCanvas(cvNav);
  state.T = computeTransform();
  drawNav();
  if (handlers.requestVtkView) handlers.requestVtkView();
}


function regionMask() {
  let found = false;
  let mask = 0;
  document.querySelectorAll('[data-region]').forEach((input) => {
    found = true;
    const region = Number(input.dataset.region);
    if (input.checked && Number.isInteger(region) && region >= 0 && region <= 7) {
      mask |= 1 << region;
    }
  });
  return found ? mask : 255;
}

function overlayMask() {
  let found = false;
  let mask = 0;
  document.querySelectorAll('[data-overlay]').forEach((input) => {
    found = true;
    const bit = Number(input.dataset.overlay);
    if (input.checked && Number.isInteger(bit) && bit > 0) mask |= bit;
  });
  mask = found ? mask : 27;
  if (state.nativeView) return state.nativeView.meta?.backend_id === 'csf' ? mask & 3 : 0;
  if (!state.routeCurrent) mask &= ~8;
  if (!state.vtkVehicleCurrent) mask &= ~16;
  return mask;
}

function regionColor(v) {
  switch (v) {
    case 0: return [70, 190, 115];
    case 1: return [238, 78, 70];
    case 2: return [245, 163, 54];
    case 3: return [180, 102, 235];
    case 4: return [235, 207, 72];
    case 6: return [210, 75, 190];
    case 7: return [188, 198, 212];
    default: return [62, 70, 82];
  }
}

// 每格可含多个高度层，顶视只从当前勾选的层中选显示颜色。
function visibleRegion(layers, visible) {
  const enabled = layers & visible;
  for (const region of [1, 2, 7, 3, 6, 4, 0, 5]) {
    if (enabled & (1 << region)) return region;
  }
  return -1;
}

// ---- 代价地图页 ----
function computeTransform() {
  if (!state.navView) return null;
  const { meta } = state.navView;
  const w_m = meta.cols * meta.resolution;
  const h_m = meta.rows * meta.resolution;
  const rect = cvNav.getBoundingClientRect();
  const pad = 24 * cvNav.width / Math.max(rect.width, 1);
  if (!state.navCamera) state.navCamera = {
    centerX: meta.origin_x + w_m / 2,
    centerY: meta.origin_y + h_m / 2,
    zoom: 1,
  };
  const scale = state.navCamera.zoom * Math.max(1e-6, Math.min(
    (cvNav.width - 2 * pad) / Math.max(w_m, 1e-6),
    (cvNav.height - 2 * pad) / Math.max(h_m, 1e-6)
  ));
  const ox = cvNav.width / 2 - (state.navCamera.centerX - meta.origin_x) * scale;
  const oy = cvNav.height / 2 - (meta.origin_y + h_m - state.navCamera.centerY) * scale;
  return { scale, ox, oy, w_m, h_m, origin_x: meta.origin_x, origin_y: meta.origin_y };
}

function worldToPix(x, y) {
  const t = state.T || computeTransform();
  if (!t) return [0, 0];
  return [
    t.ox + (x - t.origin_x) * t.scale,
    t.oy + (t.h_m - (y - t.origin_y)) * t.scale,
  ];
}

function cssToWorldNav(cssX, cssY) {
  const t = state.T || computeTransform();
  if (!t) return [0, 0];
  const rect = cvNav.getBoundingClientRect();
  const px = cssX * cvNav.width / Math.max(rect.width, 1);
  const py = cssY * cvNav.height / Math.max(rect.height, 1);
  return [
    t.origin_x + (px - t.ox) / t.scale,
    t.origin_y + (t.h_m - (py - t.oy) / t.scale),
  ];
}

function updatePlanHint() {
  const start = $('start').value.trim();
  const goal = $('goal').value.trim();
  const viaCount = $('via').value.split(/\n/).filter((value) => value.trim()).length;
  $('planHint').textContent = state.running ? '正在计算，请等待任务完成。'
    : state.nativeView ? '当前为原生算法输出，不含车辆代价地图、整车预检或路径规划；请点击“构建代价地图”回到定制导航。'
    : !$('pcd').value ? '先选择 PCD 并构建代价地图，再设置路径点。'
    : state.mapNeedsRebuild ? '建图参数已变化，当前显示为旧地图。请重新构建；开始规划也会先重建。'
    : !start || !goal ? `待设置${!start && !goal ? '起点和终点' : !start ? '起点' : '终点'}；${state.precheckMessage || '可在地图上点选或输入坐标。'}`
    : state.precheckMessage ? state.precheckMessage
    : `起终点已设置 · ${viaCount} 个中间点。点击顶部“开始路径规划”。`;
}

function drawWaypointChecks() {
  if (state.mapNeedsRebuild) return;
  const [length, width] = $('veh').value.split(',').map(Number);
  const margin = Number($('margin').value);
  if (![length, width, margin].every(Number.isFinite) || length <= 0 || width <= 0 || margin < 0) return;
  const halfLength = length / 2 + margin;
  const halfWidth = width / 2 + margin;
  const footprint = (pose, color, dashed) => {
    if (!pose || ![pose.x, pose.y, pose.yaw].every(Number.isFinite)) return;
    const co = Math.cos(pose.yaw), si = Math.sin(pose.yaw);
    ctxNav.beginPath();
    [[halfLength, halfWidth], [halfLength, -halfWidth], [-halfLength, -halfWidth], [-halfLength, halfWidth]]
      .forEach(([x, y], i) => {
        const [px, py] = worldToPix(pose.x + co * x - si * y, pose.y + si * x + co * y);
        if (i) ctxNav.lineTo(px, py); else ctxNav.moveTo(px, py);
      });
    ctxNav.closePath();
    ctxNav.strokeStyle = color;
    ctxNav.lineWidth = 2 * (window.devicePixelRatio || 1);
    ctxNav.setLineDash(dashed ? [5 * (window.devicePixelRatio || 1), 4 * (window.devicePixelRatio || 1)] : []);
    ctxNav.stroke();
    const [cx, cy] = worldToPix(pose.x, pose.y);
    const [fx, fy] = worldToPix(pose.x + co * halfLength, pose.y + si * halfLength);
    ctxNav.beginPath(); ctxNav.moveTo(cx, cy); ctxNav.lineTo(fx, fy); ctxNav.stroke();
  };
  ctxNav.save();
  for (const check of state.waypointChecks) {
    const conflictColor = check.low_obstacle_required ? '#f5a336' : '#ff3c63';
    ctxNav.fillStyle = conflictColor;
    for (const [row, col] of check.blocked_cells || []) {
      const m = state.navView.meta;
      const [x, y] = worldToPix(m.origin_x + col * m.resolution, m.origin_y + (row + 1) * m.resolution);
      ctxNav.fillRect(x, y, m.resolution * state.T.scale, m.resolution * state.T.scale);
    }
    footprint(check.requested, check.requested_valid ? '#62c9ff' : conflictColor, false);
    if (check.valid && !check.requested_valid) {
      footprint(check.accepted, check.low_obstacle_required ? '#f5a336' : '#62c9ff', true);
    }
  }
  ctxNav.restore();
}

function lowObstacleCellStatus(index) { return model.lowObstacleCellStatus(index); }
function lowObstaclePlanStatus(result) { return model.lowObstaclePlanStatus(result); }
function drawPickedPoints() {
  const rect = cvNav.getBoundingClientRect();
  const ratio = cvNav.width / Math.max(rect.width, 1);
  const drawPoint = (text, label, color) => {
    const parts = text.trim().split(',');
    if (parts.length < 2 || parts.length > 3 || parts.some((part) => !part.trim())) return;
    const values = parts.map(Number);
    if (!values.every(Number.isFinite)) return;
    const [x, y] = worldToPix(values[0], values[1]);
    ctxNav.beginPath();
    ctxNav.arc(x, y, 6 * ratio, 0, 2 * Math.PI);
    ctxNav.fillStyle = color;
    ctxNav.fill();
    ctxNav.lineWidth = 2 * ratio;
    ctxNav.strokeStyle = '#0d1014';
    ctxNav.stroke();
    ctxNav.font = `bold ${13 * ratio}px "Microsoft YaHei", sans-serif`;
    ctxNav.lineWidth = 3 * ratio;
    ctxNav.strokeText(label, x + 10 * ratio, y - 8 * ratio);
    ctxNav.fillStyle = color;
    ctxNav.fillText(label, x + 10 * ratio, y - 8 * ratio);
  };
  drawPoint($('start').value, '起点', '#5dcc80');
  drawPoint($('goal').value, '终点', '#ff6276');
  $('via').value.split(/\n/).map((text) => text.trim()).filter(Boolean)
    .forEach((text, index) => drawPoint(text, `中间点 ${index + 1}`, '#ffe16b'));
  drawPoint($('inspect').value, '车高检查', '#62c9ff');
}

function drawGroundCompletions(visible) {
  if (!$('showCompletion').checked || !state.navView.groundCompletions?.length) return;
  const m = state.navView.meta;
  ctxNav.save();
  ctxNav.globalAlpha = 0.85;
  for (const record of state.navView.groundCompletions) {
    const index = record.index;
    if (!Number.isInteger(index) || index < 0 || index >= m.rows * m.cols) continue;
    const base = (state.navView.baseRegion || state.navView.region)?.[index] ?? 5;
    const layers = state.navView.layerMask?.[index] ?? (1 << base);
    if (visibleRegion(layers, visible) < 0) continue;
    const kind = state.navView.completionKind?.[index] ?? record.kind;
    if (kind !== 1 && kind !== 2) continue;
    const row = Math.floor(index / m.cols), col = index % m.cols;
    const [x, y] = worldToPix(m.origin_x + col * m.resolution, m.origin_y + (row + 1) * m.resolution);
    ctxNav.fillStyle = kind === 1 ? '#39cbd5' : '#ffd75a';
    ctxNav.fillRect(x, y, m.resolution * state.T.scale, m.resolution * state.T.scale);
  }
  ctxNav.restore();
}

function mapRaster(visible) {
  if (cachedRaster?.map === state.navView && cachedRaster.visible === visible) return cachedRaster.canvas;
  const { rows, cols } = state.navView;
  const imageCanvas = document.createElement('canvas');
  imageCanvas.width = cols;
  imageCanvas.height = rows;
  const imageContext = imageCanvas.getContext('2d');
  const image = imageContext.createImageData(cols, rows);
  const baseRegion = state.navView.baseRegion || state.navView.region;
  const inflated = state.navView.inflated || [];
  for (let row = 0; row < rows; row++) {
    for (let col = 0; col < cols; col++) {
      const cell = row * cols + col;
      const base = baseRegion[cell] ?? 5;
      const layers = state.navView.layerMask?.[cell] ?? ((1 << base) | (inflated[cell] ? 1 << 4 : 0));
      const region = visibleRegion(layers, visible);
      const [red, green, blue] = region >= 0 ? regionColor(region) : [13, 16, 20];
      const offset = ((rows - 1 - row) * cols + col) * 4;
      image.data[offset] = red;
      image.data[offset + 1] = green;
      image.data[offset + 2] = blue;
      image.data[offset + 3] = 255;
    }
  }
  imageContext.putImageData(image, 0, 0);
  cachedRaster = { map: state.navView, visible, canvas: imageCanvas };
  return imageCanvas;
}

function drawNav() {
  updatePlanHint();
  updateMapFreshness();
  ctxNav.setTransform(1, 0, 0, 1, 0, 0);
  ctxNav.fillStyle = '#0d1014';
  ctxNav.fillRect(0, 0, cvNav.width, cvNav.height);
  if (!state.navView) {
    cachedRaster = null;
    ctxNav.save();
    ctxNav.fillStyle = '#9aafc4';
    ctxNav.font = `${14 * (window.devicePixelRatio || 1)}px "Microsoft YaHei", sans-serif`;
    ctxNav.textAlign = 'center';
    ctxNav.fillText(state.running ? '正在计算，请查看底部运行状态'
      : state.nativeView ? '原生算法输出已在“内嵌 VTK · 阶段验证”显示，不是车辆代价地图'
      : '选择 PCD 文件，然后点击顶部“构建代价地图”', cvNav.width / 2, cvNav.height / 2);
    ctxNav.restore();
    return;
  }
  state.T = computeTransform();
  const { rows, cols, path } = state.navView;
  const visible = regionMask();
  const dw = cols * state.navView.meta.resolution * state.T.scale;
  const dh = rows * state.navView.meta.resolution * state.T.scale;
  ctxNav.imageSmoothingEnabled = false;
  ctxNav.drawImage(mapRaster(visible), state.T.ox, state.T.oy, dw, dh);
  drawGroundCompletions(visible);
  if (path && path.length) {
    ctxNav.beginPath();
    path.forEach((p, i) => {
      const [x, y] = worldToPix(p.x, p.y);
      if (!i) ctxNav.moveTo(x, y); else ctxNav.lineTo(x, y);
    });
    ctxNav.strokeStyle = '#ff6b3d';
    ctxNav.lineWidth = 2 * (window.devicePixelRatio || 1);
    ctxNav.stroke();
    const [sx, sy] = worldToPix(path[0].x, path[0].y);
    const [gx, gy] = worldToPix(path[path.length - 1].x, path[path.length - 1].y);
    ctxNav.fillStyle = '#5dcc80';
    ctxNav.beginPath(); ctxNav.arc(sx, sy, 7, 0, 6.3); ctxNav.fill();
    ctxNav.fillStyle = '#ff6276';
    ctxNav.beginPath(); ctxNav.arc(gx, gy, 7, 0, 6.3); ctxNav.fill();
  }
  drawWaypointChecks();
  drawPickedPoints();
}


function settingsStatus(message, state = '') {
  $('settingsStatus').textContent = message;
  $('settingsStatus').dataset.state = state;
}


function updateGroundBackendControls() {
  const backend = groundBackends[$('groundBackend').value] ? $('groundBackend').value : 'local';
  if ($('groundBackend').value !== backend) $('groundBackend').value = backend;
  for (const { field, input, wrapper } of pipelineFieldNodes.values()) {
    const backendVisible = !field.backends || field.backends.includes(backend);
    const enabledBy = field.enabledBy ? pipelineFieldNodes.get(field.enabledBy)?.input.checked : true;
    wrapper.hidden = !backendVisible;
    input.disabled = !backendVisible || !enabledBy;
  }
  updateNativeOutputAvailability();
  updateRefinementEffective();
}

function updateRefinementEffective() {
  const number = id => Number(pipelineFieldNodes.get(id)?.input.value);
  const enabled = id => pipelineFieldNodes.get(id)?.input.checked;
  const set = (stage, text) => { const target = $(`refinement-effective-${stage}`); if (target) target.textContent = text; };
  const inlier = number('groundInlier'), classify = number('groundClassify');
  const normalize = Math.min(inlier, number('normalizeMaxDepth'));
  set('normalization', !enabled('groundNormalizationEnabled') ? '已关闭：保留原待定观测。'
    : normalize <= classify ? `有效区间为空：最大向下残差 ${normalize} m ≤ 近地分类容差 ${classify} m，本步不会归一任何点。`
      : `有效负残差区间：[-${normalize.toFixed(3)}, -${classify.toFixed(3)}) m。上限取拟合容差与本步深度的较小值；必须已有同一道路支撑且无低障/车体实体。`);
  set('ghost_removal', !enabled('groundGhostRemovalEnabled') ? '已关闭：保留未归一的待定观测。'
    : `有效向下深度 ≤ ${Math.min(number('maxStep'), inlier + classify, number('ghostMaxDepth')).toFixed(3)} m，取落差阈值、拟合+分类容差和本步上限的最小值；仅处理归一未通过的分量。`);
  set('completion', !enabled('groundCompletion') ? '已关闭：不回收真实近地点，也不推断孔洞。'
    : `共享约束：平面预测/真实残差 ≤ ${classify} m，法向点积 ≥ ${number('groundMinNormalZ')}，实测点回收半径 ${number('supportRadius')} m，实点参考地面搜索半径 ${number('obstacleGroundRadius')} m。须同一道路连通区域的同层地面完整包围、不触边、不含实体，并通过车辆净空；新增格不作后续支撑。`);
}

function updateMapFreshness() {
  const target = $('mapFreshness');
  if (!target) return;
  target.dataset.state = state.mapNeedsRebuild ? 'stale' : state.navView ? 'current' : 'empty';
  target.textContent = state.nativeView ? '当前显示原生算法输出；不含车辆代价地图'
    : state.mapNeedsRebuild ? '地图参数已变化 · 需要重新构建'
      : state.navView ? '已建地图参数与当前设置一致' : '尚未构建代价地图';
}

function validatePipelineForm() {
  let firstError = '';
  for (const { field, input, error, wrapper } of pipelineFieldNodes.values()) {
    if (wrapper.hidden) continue;
    const value = field.type === 'boolean' ? input.checked : input.value;
    const valid = pipeline.validateField(field, value);
    input.setAttribute('aria-invalid', valid ? 'false' : 'true');
    error.hidden = valid;
    error.textContent = valid ? '' : `${field.label}格式或范围无效`;
    wrapper.classList.toggle('invalid', !valid);
    if (!valid && !firstError) firstError = error.textContent;
  }
  const classify = pipelineFieldNodes.get('groundClassify');
  const inlier = pipelineFieldNodes.get('groundInlier');
  if (!firstError && classify && inlier && Number(classify.input.value) > Number(inlier.input.value)) {
    firstError = '近地分类容差不得大于近地审核 / 拟合容差';
    classify.input.setAttribute('aria-invalid', 'true');
    classify.error.hidden = false;
    classify.error.textContent = firstError;
    classify.wrapper.classList.add('invalid');
  }
  for (const status of [$('pipelineValidation'), $('performanceValidation')]) {
    if (!status) continue;
    status.dataset.state = firstError ? 'error' : 'ready';
    status.textContent = firstError || (status.id === 'performanceValidation'
      ? '参数格式有效' : '参数格式有效；质量参数修改后需重建地图，性能参数按提示在下次任务生效');
  }
  updateRefinementEffective();
  return firstError;
}

const stageLabels = {
  load: '读取点云', roi: '范围裁切', voxel: '体素处理',
  noise: '分离前孤立点去噪', ground: '地面分离', post_noise: '非地面二次去噪',
  classification: '网格初始分类', normalization: '4.1 近地点归一',
  ghost_removal: '4.2 疑似残影剔除', completion: '4.3 封闭小孔补全',
  costmap: '代价网格合计（含审核）', export: '导出与文件写入', plan: '车辆规划',
};
function initializePipelineProgress() {
  const list = $('pipelineProgress');
  if (!list) return;
  list.replaceChildren();
  for (const [stage, label] of Object.entries(stageLabels)) {
    const item = document.createElement('li');
    item.id = `pipeline-progress-${stage}`;
    item.dataset.stage = stage;
    item.textContent = `${label} · 等待`;
    list.append(item);
  }
}

function clearPipelineProgress(message = '等待任务') {
  const status = $('pipelineRunStatus');
  if (status) status.textContent = message;
  initializePipelineProgress();
}

function updatePipelineStage(record) {
  const stage = record?.stage;
  if (!record || !Object.hasOwn(stageLabels, stage)) return;
  const item = $(`pipeline-progress-${stage}`);
  if (!item) return;
  const count = (value, kind) => Number.isFinite(value)
    ? `${Number(value).toLocaleString()} ${kind === 'cells' ? '格' : ['waypoints', 'path_points'].includes(kind) ? '路径点' : '点'}` : '';
  const counts = [count(record.input_count, record.input_kind), count(record.output_count, record.output_kind)]
    .filter(Boolean).join(' → ');
  let detail = stage === 'ground' && Number.isFinite(record.ground_points)
    ? `地面 ${Number(record.ground_points).toLocaleString()} 点 · 非地面 ${Number(record.non_ground_points || 0).toLocaleString()} 点`
    : stage === 'costmap' && Number.isFinite(record.free_cells)
      ? `可行 ${Number(record.free_cells).toLocaleString()} · 未知 ${Number(record.unknown_cells || 0).toLocaleString()} · 占据 ${Number(record.occupied_cells || 0).toLocaleString()} 格`
      : stage === 'plan' && typeof record.success === 'number' ? record.success ? '成功' : '失败' : '';
  if (stage === 'post_noise') detail = `剔除 ${Number(record.rejected_points || 0).toLocaleString()} 点（含证据审核小簇 ${Number(record.fragment_rejected_points || 0).toLocaleString()} 点）；地面保持不变`;
  if (['normalization', 'ghost_removal', 'completion'].includes(stage)) {
    const reasons = { rejected_size: '规模超限', rejected_support: '无可靠同层支撑', rejected_height: '高度不符',
      rejected_neighbours: '可靠邻居不足', rejected_neighbors: '可靠邻居不足', rejected_boundary: '边界/道路不符',
      rejected_normal: '法向冲突', rejected_clearance: '净空不足', rejected_edge: '连接外边缘',
      rejected_prediction: '预测不一致', rejected_reference: '回收来源不符', rejected_obstacle: '存在实体' };
    const rejected = Object.entries(record).filter(([key, value]) => key.startsWith('rejected_') && Number(value) > 0)
      .map(([key, value]) => `${reasons[key] || '其他约束未通过'} ${value}`).join('，');
    const points = stage === 'completion' ? `核验真实观测 ${record.accepted_points || 0} 点` : `${record.accepted_points || 0} 点`;
    detail = `候选 ${record.candidate_components || 0} 组 · 接受 ${record.accepted_components || 0} 组 / ${record.accepted_cells || 0} 格 / ${points}${rejected ? `；${rejected}` : ''}`;
  }
  const timing = Number.isFinite(record.elapsed_ms) ? `${record.elapsed_ms.toFixed(0)} ms` : '耗时未知';
  item.textContent = `${stageLabels[stage]} · ${record.skipped ? '跳过' : timing}${counts ? ` · ${counts}` : ''}${detail ? ` · ${detail}` : ''}`;
  item.dataset.state = record.skipped ? 'skipped' : 'done';
  const status = $('pipelineRunStatus');
  if (status) status.textContent = `处理中：${stageLabels[stage]}（${timing}）`;
  return stageLabels[stage];
}

function setPipelineStatus(message, stateName = '') {
  const status = $('pipelineRunStatus');
  if (status) {
    status.textContent = message;
    status.dataset.state = stateName;
  }
}

function updateNativeOutputAvailability() {
  const button = $('btnNativeOutput');
  if (!button) return;
  const supported = ['grid_map', 'csf'].includes($('groundBackend').value);
  button.disabled = !supported;
  button.title = supported
    ? '使用完整原始 PCD 与开源算法官方默认参数；不构建车辆代价地图，不使用当前项目参数、ROI 或路径点。'
    : '原生算法输出仅支持 grid_map 或 CSF 后端';
  for (const id of ['btnRun', 'btnAuto']) {
    const planButton = $(id);
    if (!planButton) continue;
    planButton.disabled = !!state.nativeView;
    planButton.title = state.nativeView ? '原生算法输出不含车辆代价地图，不能预检或规划' : '';
  }
  if ($('vtkTop')) {
    $('vtkTop').disabled = !!state.nativeView;
    $('vtkTop').hidden = !!state.nativeView;
  }
  updateNativeLayerControls();
}

function updateNativeLayerControls() {
  const backend = state.nativeView?.meta?.backend_id;
  document.querySelectorAll('[data-region]').forEach((input) => {
    input.disabled = !!backend;
    if (input.parentElement) input.parentElement.hidden = !!backend;
  });
  document.querySelectorAll('[data-overlay]').forEach((input) => {
    const allowed = backend === 'csf' && ['1', '2'].includes(input.dataset.overlay);
    input.disabled = !!backend && !allowed;
    if (input.parentElement) input.parentElement.hidden = !!backend && !allowed;
  });
}


function backendParameterSummary(id, parameters) {
  if (!parameters || typeof parameters !== 'object' || Array.isArray(parameters)) return '';
  const number = (key) => Number.isFinite(parameters[key]) ? String(parameters[key]) : '';
  if (id === 'local') {
    const parts = [];
    const voxel = number('voxel_xy');
    const inlier = number('inlier_threshold');
    const classify = number('classification_threshold');
    if (voxel) parts.push(`块 ${voxel}m`);
    if (inlier) parts.push(`拟合 ${inlier}m`);
    if (classify) parts.push(`分类 ${classify}m`);
    return parts.length ? ` · ${parts.join(' · ')}` : '';
  }
  if (id === 'grid_map') {
    const tolerance = number('cluster_tolerance');
    const points = number('min_cluster_points') || number('cluster_min_points');
    const parts = [];
    if (tolerance) parts.push(`点簇 ${tolerance}m`);
    if (points) parts.push(`≥${points}点`);
    return parts.length ? ` · ${parts.join(' · ')}` : '';
  }
  if (id === 'csf') {
    const parts = [];
    const resolution = number('resolution') || number('cloth_resolution');
    const threshold = number('threshold') || number('class_threshold');
    const rigidness = number('rigidness');
    const iterations = number('iterations');
    if (resolution) parts.push(`布料 ${resolution}m`);
    if (threshold) parts.push(`阈值 ${threshold}m`);
    if (rigidness) parts.push(`刚性 ${rigidness}`);
    if (iterations) parts.push(`${iterations}次`);
    if (typeof parameters.slope_smoothing === 'boolean') {
      parts.push(parameters.slope_smoothing ? '坡面后处理开' : '坡面后处理关');
    }
    return parts.length ? ` · ${parts.join(' · ')}` : '';
  }
  return '';
}


function updateBackendResult(meta) {
  if (!meta) {
    $('backendResult').textContent = '当前结果：尚未构建';
    $('backendResult').title = '';
    return;
  }
  const id = typeof meta.backend_id === 'string' ? meta.backend_id : '';
  const label = typeof meta.backend_label === 'string' && meta.backend_label.trim()
    ? meta.backend_label.trim() : groundBackends[id] || '旧导出未标注后端';
  const revision = typeof meta.backend_revision === 'string' ? meta.backend_revision.trim() : '';
  const revisionText = revision ? ` · 版本 ${revision.slice(0, 7)}` : '';
  const parameters = backendParameterSummary(id, meta.backend_parameters);
  $('backendResult').textContent = `当前结果：${label}${parameters}${revisionText}`;
  $('backendResult').title = revision ? `实际后端：${label}\n上游版本：${revision}` : `实际后端：${label}`;
}

function updateNativeResult(meta) {
  const id = typeof meta?.backend_id === 'string' ? meta.backend_id : '';
  const label = typeof meta?.backend_label === 'string' && meta.backend_label.trim()
    ? meta.backend_label.trim() : groundBackends[id] || '原生算法';
  const revision = typeof meta?.backend_revision === 'string' ? meta.backend_revision.trim() : '';
  const summary = backendParameterSummary(id, meta?.backend_parameters);
  $('backendResult').textContent = `原生算法输出：${label}${summary}${revision ? ` · 版本 ${revision.slice(0, 7)}` : ''}`;
  $('backendResult').title = revision
    ? `原生算法输出，不是车辆代价地图\n上游版本：${revision}`
    : '原生算法输出，不是车辆代价地图';
}


function activatePanel(name) {
  state.settingsPanel = name;
  document.querySelectorAll('.tab').forEach(tab => tab.classList.remove('active'));
  document.querySelectorAll('.panel').forEach(panel => panel.classList.remove('active'));
  const tab = document.querySelector('.tab[data-panel="' + name + '"]');
  const panel = $('panel-' + name);
  if (tab) tab.classList.add('active');
  if (panel) panel.classList.add('active');
  resizeAll();
  if (name === 'dbg' && handlers.requestVtkView) handlers.requestVtkView();
  if (handlers.scheduleSettingsSave) handlers.scheduleSettingsSave();
}
function activateSidePanel(name) {
  const panelName = ['pipeline', 'performance'].includes(name) ? name : 'waypoints';
  document.querySelectorAll('[data-side-panel]').forEach(button => {
    const active = button.dataset.sidePanel === panelName;
    button.classList.toggle('active', active);
    button.setAttribute('aria-selected', active ? 'true' : 'false');
  });
  document.querySelectorAll('.side-panel').forEach(panel => {
    panel.hidden = panel.id !== `side-${panelName}`;
  });
  if (panelName !== 'waypoints') validatePipelineForm();
}
function log(message) {
  $('log').textContent += message + '\n';
  $('log').scrollTop = $('log').scrollHeight;
}

function updateVtkControlsSummary() {
  const summary = $('vtkControlsSummary');
  summary.textContent = `｜${stageName()}｜点径 ${Number($('vtkPointSize').value)} px`;
  summary.parentElement.title = `阶段与显示设置${summary.textContent}`;
}

function updateVtkPointSize() {
  $('vtkPointSizeValue').textContent = `${Number($('vtkPointSize').value)} px`;
  updateVtkControlsSummary();
}

function applySettings(settings) {
  for (const id of settingValueIds) if (typeof settings.values?.[id] === 'string') $(id).value = settings.values[id];
  for (const id of settingCheckIds) if (typeof settings.checks?.[id] === 'boolean') $(id).checked = settings.checks[id];
  for (const id of settingDetailIds) if (typeof settings.details?.[id] === 'boolean') $(id).open = settings.details[id];
  if (Number.isInteger(settings.regionMask)) {
    document.querySelectorAll('[data-region]').forEach(input => { input.checked = !!(settings.regionMask & (1 << Number(input.dataset.region))); });
  }
  if (Number.isInteger(settings.overlayMask)) {
    document.querySelectorAll('[data-overlay]').forEach(input => { input.checked = !!(settings.overlayMask & Number(input.dataset.overlay)); });
  }
  updateVtkPointSize();
  if (settings.panel === 'nav' || settings.panel === 'dbg') activatePanel(settings.panel);
  updateGroundBackendControls();
  validatePipelineForm();
  updateMapFreshness();
}

function renderWaypointChecks(checks, roles) {
  const lines = checks.map((check, index) => {
    const p = check.requested;
    const label = roles[index] || `路径点 ${index + 1}`;
    const where = p ? ` (${p.x.toFixed(3)}, ${p.y.toFixed(3)})` : '';
    let stateText = check.low_obstacle_required
      ? check.valid ? '该候选需低障条件通行才可放置' : '低障条件候选仍未通过整车验证'
      : check.valid ? check.requested_valid ? '当前整车位姿可放置'
        : '原位姿有冲突，2 米内存在可用候选' : '未找到有效整车位姿';
    if (check.valid && !check.requested_valid && check.accepted && p) {
      const a = check.accepted;
      stateText += ` (${a.x.toFixed(3)}, ${a.y.toFixed(3)})，偏移 ${Math.hypot(a.x - p.x, a.y - p.y).toFixed(3)} m，朝向 ${(a.yaw * 180 / Math.PI).toFixed(1)}°`;
    }
    return `${label}${where}：${stateText}${check.reason ? `；${check.reason}` : ''}`;
  });
  $('waypointStatus').textContent = lines.join('\n');
  return lines;
}

function clearVtkImage() {
  if (typeof cvDbg.removeAttribute === 'function') cvDbg.removeAttribute('src');
  else cvDbg.src = '';
  decodedVtkGeneration = null;
  decodedVtkElapsedMs = null;
  pendingVtkDecode = null;
  $('stageInfo').textContent = '未加载';
  $('stageDescription').textContent = '构建地图或打开原生输出后显示阶段说明。';
}
function updateNativeStageControls() {
  const stage = $('stageSel');
  if (!stage || !stage.options) return;
  const allowed = state.nativeView?.stages;
  for (const option of stage.options) option.disabled = !!allowed && !allowed.includes(option.value);
  if (allowed && !allowed.includes(stage.value)) stage.value = allowed[0] || 'raw';
  updateVtkControlsSummary();
}


function stageName() {
  const stage = $('stageSel');
  return stage && stage.selectedOptions && stage.selectedOptions[0]
    ? stage.selectedOptions[0].text : 'VTK';
}

function stageInfoText(generation, sequence) {
  const frame = Number.isFinite(sequence) ? ` #${sequence}` : '';
  const decoded = decodedVtkGeneration === generation && Number.isFinite(decodedVtkElapsedMs)
    ? ` · 首次图像解码 ${decodedVtkElapsedMs.toFixed(1)} ms` : '';
  return `${stageName()}：已显示 VTK 帧${frame}${decoded}`;
}

function vtkDecodeNow() {
  return typeof window.performance?.now === 'function' ? window.performance.now() : Date.now();
}

function showVtkFrame(frame) {
  if (!(state.navView || state.nativeView) || !frame || typeof frame.image !== 'string') return;
  const generation = Number(frame.generation);
  if (Number.isSafeInteger(generation)) {
    if (generation < state.vtkFrameGeneration) return;
    if (generation > state.vtkFrameGeneration) state.vtkFrameSequence = -1;
    state.vtkFrameGeneration = generation;
  }
  const sequence = Number(frame.sequence);
  if (Number.isFinite(sequence) && sequence < state.vtkFrameSequence) return;
  if (Number.isFinite(sequence)) state.vtkFrameSequence = sequence;
  cvDbg.src = frame.image;
  $('stageDescription').textContent = typeof frame.description === 'string' && frame.description
    ? frame.description : '当前阶段没有完整说明。';
  const frameGeneration = Number.isSafeInteger(generation) ? generation : state.vtkFrameGeneration;
  const frameSequence = Number.isFinite(sequence) ? sequence : state.vtkFrameSequence;
  if (decodedVtkGeneration !== frameGeneration) {
    decodedVtkGeneration = null;
    decodedVtkElapsedMs = null;
  }
  if (pendingVtkDecode && (pendingVtkDecode.generation !== frameGeneration ||
      pendingVtkDecode.sequence !== frameSequence)) pendingVtkDecode = null;
  $('stageInfo').textContent = stageInfoText(frameGeneration, frameSequence);
  if (decodedVtkGeneration !== frameGeneration && !pendingVtkDecode && typeof cvDbg.decode === 'function') {
    const attempt = { generation: frameGeneration, sequence: frameSequence, stage: stageName(), startedAt: vtkDecodeNow() };
    pendingVtkDecode = attempt;
    try {
      Promise.resolve(cvDbg.decode()).then(() => {
        if (pendingVtkDecode !== attempt) return;
        if (state.vtkFrameGeneration !== attempt.generation || state.vtkFrameSequence !== attempt.sequence ||
            stageName() !== attempt.stage) {
          pendingVtkDecode = null;
          return;
        }
        decodedVtkGeneration = attempt.generation;
        decodedVtkElapsedMs = Math.max(0, vtkDecodeNow() - attempt.startedAt);
        pendingVtkDecode = null;
        $('stageInfo').textContent = stageInfoText(attempt.generation, state.vtkFrameSequence);
      }).catch(() => {
        if (pendingVtkDecode === attempt) pendingVtkDecode = null;
      });
    } catch (_) {
      if (pendingVtkDecode === attempt) pendingVtkDecode = null;
    }
  }
}


    function readForm() {
      const values = Object.fromEntries(settingValueIds.map(id => [id, $(id)?.value ?? '']));
      const checks = Object.fromEntries(settingCheckIds.map(id => [id, !!$(id)?.checked]));
      let regions = 0, overlays = 0, hasRegions = false, hasOverlays = false;
      document.querySelectorAll('[data-region]').forEach(input => { hasRegions = true; if (input.checked) regions |= 1 << Number(input.dataset.region); });
      document.querySelectorAll('[data-overlay]').forEach(input => { hasOverlays = true; if (input.checked) overlays |= Number(input.dataset.overlay); });
      const panel = document.querySelector('.tab.active')?.dataset.panel || 'nav';
      const details = Object.fromEntries(settingDetailIds.map(id => [id, !!$(id)?.open]));
      return { values, checks, regionMask: hasRegions ? regions : 255, overlayMask: hasOverlays ? overlays : 27, panel, details };
    }
    function on(target, event, handler, options) {
      const element = typeof target === 'string' ? $(target) : target;
      if (element) element.addEventListener(event, handler, options);
    }
    function start() {
      updateVtkControlsSummary();
      fitCanvas(cvNav);
      document.querySelectorAll('.tab').forEach(tab => { tab.onclick = () => activatePanel(tab.dataset.panel); });
      document.querySelectorAll('[data-side-panel]').forEach(button => {
        button.onclick = () => activateSidePanel(button.dataset.sidePanel);
      });
      activateSidePanel('waypoints');
      initializePipelineProgress();
      updateGroundBackendControls();
      validatePipelineForm();
      updateMapFreshness();
      window.addEventListener('resize', resizeAll);
      if (typeof ResizeObserver === 'function') {
        new ResizeObserver(resizeAll).observe(cvNav);
        new ResizeObserver(() => { if (handlers.requestVtkView) handlers.requestVtkView(); }).observe(cvDbg);
      }
    }
    function drawDebug() { if (handlers.requestVtkView) handlers.requestVtkView(); }
    return {
      get: $, all: (selector) => [...document.querySelectorAll(selector)], on,
      cvNav, cvDbg, readForm, start, drawNav, drawDebug, resizeAll, fitCanvas,
      computeTransform, worldToPix, cssToWorldNav, regionMask, overlayMask, visibleRegion,
      updatePlanHint, log, lowObstacleCellStatus, lowObstaclePlanStatus,
      applySettings, updateVtkPointSize, updateVtkControlsSummary, renderWaypointChecks, clearVtkImage,
      updateGroundBackendControls, updateNativeOutputAvailability, updateNativeLayerControls,
      backendParameterSummary, updateBackendResult, updateNativeResult, settingsStatus, activatePanel,
      updateNativeStageControls, stageName, showVtkFrame,
      updatePipelineStage, clearPipelineProgress, setPipelineStatus, updateMapFreshness,
      validatePipelineForm, activateSidePanel,
      setHandlers: (next) => Object.assign(handlers, next),
    };
  };
  if (typeof module === 'object' && module.exports) module.exports = { createView: api.createView };
})();
