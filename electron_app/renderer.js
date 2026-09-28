const $ = (id) => document.getElementById(id);
const cvNav = $('cvNav');
const ctxNav = cvNav.getContext('2d');
const cvDbg = $('cvDbg');

let navView = null;
let stages = null;
let nativeView = null;
let T = null;
let running = false;
let vtkBusy = false;
let vtkScheduled = false;
let vtkNeedView = false;
let vtkDirect = null;
let vtkDrag = null;
let vtkWheel = 0;
let vtkFrameSequence = -1;
let vtkFrameGeneration = -1;
let vtkRequestEpoch = 0;
let vtkPointer = null;
let navCamera = null;
let navPointer = null;
let navSuppressClick = false;
let waypointChecks = [];
let checkRoles = [];
let checkSequence = 0;
let checkTimer = null;
let mapNeedsRebuild = false;
let routeCurrent = true;
let vtkVehicleCurrent = true;
let establishedInspect = '';
let precheckMessage = '';
const groundBackends = {
  local: '自实现局部平面',
  grid_map: 'grid_map 高程',
  csf: 'CSF 地面分离',
};
const mapParameterIds = ['res', 'voxel', 'groundVoxel', 'groundInlier', 'groundClassify',
  'noiseRadius', 'noiseNeighbors', 'supportRadius', 'obstacleGroundRadius', 'maxStep',
  'groundBackend', 'gridClusterTolerance', 'gridMinClusterPoints', 'csfResolution',
  'csfThreshold', 'csfRigidness', 'csfIterations'];
const mapCheckIds = ['csfSlopeSmoothing'];
const settingValueIds = ['veh', 'radius', 'margin', 'planner', ...mapParameterIds, 'stageSel'];
const settingCheckIds = ['reverse', 'smooth', 'showCompletion', 'csfSlopeSmoothing'];
const settingDetailIds = ['mapSettings', 'backendSettings', 'vehicleSettings', 'inspectSettings', 'logPanel'];
let settingsPanel = document.querySelector?.('.tab.active')?.dataset.panel || 'nav';
let settingsReady = false;
let settingsTimer = null;
let settingsLastSnapshot = '';
let settingsSaveTail = Promise.resolve();

function collectSettings() {
  let overlay = 0;
  document.querySelectorAll('[data-overlay]').forEach(input => {
    if (input.checked) overlay |= Number(input.dataset.overlay);
  });
  return {
    values: Object.fromEntries(settingValueIds.map(id => [id, $(id).value])),
    checks: Object.fromEntries(settingCheckIds.map(id => [id, $(id).checked])),
    regionMask: regionMask(), overlayMask: overlay, panel: settingsPanel,
    details: Object.fromEntries(settingDetailIds.map(id => [id, !!$(id).open])),
  };
}

function settingsStatus(message, state = '') {
  $('settingsStatus').textContent = message;
  $('settingsStatus').dataset.state = state;
}

function applySettings(settings) {
  for (const id of settingValueIds) if (typeof settings.values?.[id] === 'string') $(id).value = settings.values[id];
  for (const id of settingCheckIds) if (typeof settings.checks?.[id] === 'boolean') $(id).checked = settings.checks[id];
  for (const id of settingDetailIds) if (typeof settings.details?.[id] === 'boolean') $(id).open = settings.details[id];
  if (Number.isInteger(settings.regionMask)) {
    document.querySelectorAll('[data-region]').forEach(input => {
      input.checked = !!(settings.regionMask & (1 << Number(input.dataset.region)));
    });
  }
  if (Number.isInteger(settings.overlayMask)) {
    document.querySelectorAll('[data-overlay]').forEach(input => {
      input.checked = !!(settings.overlayMask & Number(input.dataset.overlay));
    });
  }
  if (settings.panel === 'nav' || settings.panel === 'dbg') activatePanel(settings.panel);
  updateGroundBackendControls();
}

function updateGroundBackendControls() {
  const backend = groundBackends[$('groundBackend').value] ? $('groundBackend').value : 'local';
  if ($('groundBackend').value !== backend) $('groundBackend').value = backend;
  document.querySelectorAll('[data-ground-backend]').forEach((element) => {
    element.hidden = element.dataset.groundBackend !== backend;
  });
  $('backendSettingsSummary').textContent = `当前后端参数 · ${groundBackends[backend]}`;
  updateNativeOutputAvailability();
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
    planButton.disabled = !!nativeView;
    planButton.title = nativeView ? '原生算法输出不含车辆代价地图，不能预检或规划' : '';
  }
  if ($('vtkTop')) {
    $('vtkTop').disabled = !!nativeView;
    $('vtkTop').hidden = !!nativeView;
  }
  updateNativeLayerControls();
}

function updateNativeLayerControls() {
  const backend = nativeView?.meta?.backend_id;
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

function saveSettingsSnapshot(snapshot, closeAfterSave = false) {
  clearTimeout(settingsTimer);
  const snapshotText = JSON.stringify(snapshot);
  settingsLastSnapshot = snapshotText;
  settingsStatus('正在保存配置…');
  const save = async () => {
    try {
      const result = await window.pcdnav.saveSettings(snapshot, closeAfterSave);
      if (!result.ok && settingsLastSnapshot === snapshotText) settingsLastSnapshot = '';
      if (!closeAfterSave && JSON.stringify(collectSettings()) !== snapshotText) return;
      if (!result.ok) {
        settingsStatus(`配置保存失败：${result.message || '请检查本地配置文件是否可写'}`, 'error');
        return;
      }
      $('settingsStatus').title = result.path || '';
      settingsStatus(result.warning ? `配置保存提示：${result.warning}` : '配置已自动保存', result.warning ? 'warning' : '');
    } catch (error) {
      if (settingsLastSnapshot === snapshotText) settingsLastSnapshot = '';
      if (!closeAfterSave && JSON.stringify(collectSettings()) !== snapshotText) return;
      settingsStatus(`配置保存失败：${error.message || error}`, 'error');
    }
  };
  settingsSaveTail = settingsSaveTail.then(save, save);
  return settingsSaveTail;
}

function scheduleSettingsSave() {
  if (!settingsReady) return;
  const snapshot = collectSettings();
  if (JSON.stringify(snapshot) === settingsLastSnapshot) return;
  clearTimeout(settingsTimer);
  settingsStatus('配置已修改，等待保存…');
  settingsTimer = setTimeout(() => saveSettingsSnapshot(collectSettings()), 350);
}

async function initializeSettings() {
  if (typeof window.pcdnav.getSettings !== 'function' || typeof window.pcdnav.saveSettings !== 'function') {
    settingsStatus('当前入口未启用配置保存');
    $('btnDefaults').disabled = true;
    resizeAll();
    return;
  }
  const controls = [...document.querySelectorAll('button,input,select,textarea')]
    .map(element => [element, element.disabled]);
  controls.forEach(([element]) => { element.disabled = true; });
  settingsStatus('正在读取配置…');
  try {
    const result = await window.pcdnav.getSettings();
    if (!result.ok) throw new Error(result.message || '本地配置读取失败');
    applySettings(result.settings || {});
    settingsLastSnapshot = JSON.stringify(collectSettings());
    settingsReady = true;
    $('settingsStatus').title = result.path || '';
    settingsStatus(result.warning ? `配置读取提示：${result.warning}` : '配置已读取，修改后自动保存', result.warning ? 'warning' : '');
  } catch (error) {
    settingsStatus(`配置读取失败：${error.message || error}；当前可使用默认参数，未覆盖原配置`, 'error');
  } finally {
    controls.forEach(([element, disabled]) => { element.disabled = disabled; });
    $('btnDefaults').disabled = !settingsReady;
    resizeAll();
  }
}

function collectPipelineOptions(useAuto = false, costmapOnly = false) {
  return {
    pcd: $('pcd').value, embeddedView: true,
    roi: $('roi').value.trim() || undefined, costmapOnly, autoGoals: useAuto,
    resolution: $('res').value, voxel: $('voxel').value, vehicle: $('veh').value,
    groundBackend: $('groundBackend').value,
    groundVoxel: $('groundVoxel').value, groundInlier: $('groundInlier').value,
    groundClassify: $('groundClassify').value, noiseRadius: $('noiseRadius').value,
    noiseNeighbors: $('noiseNeighbors').value, supportRadius: $('supportRadius').value,
    obstacleGroundRadius: $('obstacleGroundRadius').value, maxStep: $('maxStep').value,
    gridClusterTolerance: $('gridClusterTolerance').value,
    gridMinClusterPoints: $('gridMinClusterPoints').value,
    csfResolution: $('csfResolution').value, csfThreshold: $('csfThreshold').value,
    csfRigidness: $('csfRigidness').value, csfIterations: $('csfIterations').value,
    csfSlopeSmoothing: $('csfSlopeSmoothing').checked,
    radius: $('radius').value, margin: $('margin').value, planner: $('planner').value,
    allowReverse: $('reverse').checked, noSmooth: !$('smooth').checked,
    via: $('via').value.split(/\n/).map((value) => value.trim()).filter(Boolean),
    inspect: $('inspect').value.trim() || undefined,
    start: useAuto ? undefined : ($('start').value.trim() || undefined),
    goal: useAuto ? undefined : ($('goal').value.trim() || undefined),
  };
}

function waypointRoles(options) {
  return [options.start && '起点', ...options.via.map((_, i) => `中间点 ${i + 1}`),
    options.goal && '终点'].filter(Boolean);
}

function clearRoute() {
  routeCurrent = false;
  vtkVehicleCurrent = vtkVehicleCurrent && !!establishedInspect && establishedInspect === $('inspect').value.trim();
  if (navView) {
    navView.path = [];
    navView.meta.path_count = 0;
    navView.meta.path_length = 0;
    navView.result = null;
  }
  requestVtkView();
}

function invalidateChecks() {
  checkSequence++;
  clearTimeout(checkTimer);
  waypointChecks = [];
  checkRoles = [];
  precheckMessage = '';
  $('waypointStatus').textContent = '';
}

function showWaypointChecks(checks, roles, writeLog = true) {
  waypointChecks = checks;
  checkRoles = roles;
  const lines = checks.map((check, index) => {
    const p = check.requested;
    const label = roles[index] || `路径点 ${index + 1}`;
    const where = p ? ` (${p.x.toFixed(3)}, ${p.y.toFixed(3)})` : '';
    let state = check.valid ? check.requested_valid ? '当前整车位姿可放置'
      : '原位姿有冲突，2 米内存在可用候选' : '未找到有效整车位姿';
    if (check.valid && !check.requested_valid && check.accepted && p) {
      const a = check.accepted;
      state += ` (${a.x.toFixed(3)}, ${a.y.toFixed(3)})，偏移 ${Math.hypot(a.x - p.x, a.y - p.y).toFixed(3)} m，朝向 ${(a.yaw * 180 / Math.PI).toFixed(1)}°`;
    }
    return `${label}${where}：${state}${check.reason ? `；${check.reason}` : ''}`;
  });
  $('waypointStatus').textContent = lines.join('\n');
  if (writeLog) lines.forEach((line) => log(`整车预检 · ${line}`));
  precheckMessage = checks.some((check) => !check.valid)
    ? '部分路径点无法放置整车，请查看下方预检与红色足迹。'
    : '已找到各点可用位姿；全程可达性仍需点击“开始路径规划”验证。';
  drawNav();
  if (!running) $('statusNav').textContent = $('planHint').textContent;
}

function scheduleWaypointCheck() {
  invalidateChecks();
  if (!navView || running || typeof window.pcdnav.checkWaypoints !== 'function') return;
  const options = collectPipelineOptions();
  const roles = waypointRoles(options);
  if (!roles.length) return;
  const sequence = checkSequence;
  precheckMessage = '正在检查整车足迹、局部地面和顶部余量…';
  updatePlanHint();
  checkTimer = setTimeout(async () => {
    try {
      const response = await window.pcdnav.checkWaypoints(options);
      if (sequence !== checkSequence || running) return;
      if (response.ok) {
        mapNeedsRebuild = false;
        showWaypointChecks(response.checks || [], roles);
      } else {
        if (response.requiresRebuild) mapNeedsRebuild = true;
        precheckMessage = response.message || '整车预检失败，请查看参数';
        $('waypointStatus').textContent = precheckMessage;
        drawNav();
        $('statusNav').textContent = $('planHint').textContent;
      }
    } catch (error) {
      if (sequence !== checkSequence || running) return;
      precheckMessage = `整车预检失败：${error.message || error}`;
      $('waypointStatus').textContent = precheckMessage;
      updatePlanHint();
      $('statusNav').textContent = $('planHint').textContent;
    }
  }, 300);
}

function log(s) {
  $('log').textContent += s + '\n';
  $('log').scrollTop = $('log').scrollHeight;
}

function activatePanel(name) {
  settingsPanel = name;
  document.querySelectorAll('.tab').forEach((tab) => tab.classList.remove('active'));
  document.querySelectorAll('.panel').forEach((panel) => panel.classList.remove('active'));
  const tab = document.querySelector(`.tab[data-panel="${name}"]`);
  const panel = $(`panel-${name}`);
  if (tab) tab.classList.add('active');
  if (panel) panel.classList.add('active');
  resizeAll();
  if (name === 'dbg') requestVtkView();
  scheduleSettingsSave();
}

document.querySelectorAll('.tab').forEach((el) => {
  el.onclick = () => activatePanel(el.dataset.panel);
});

function fitCanvas(cv) {
  const rect = cv.getBoundingClientRect();
  cv.width = Math.max(1, Math.floor(rect.width * devicePixelRatio));
  cv.height = Math.max(1, Math.floor(rect.height * devicePixelRatio));
}

function resizeAll() {
  fitCanvas(cvNav);
  T = computeTransform();
  drawNav();
  requestVtkView();
}
window.addEventListener('resize', resizeAll);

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
  if (nativeView) return nativeView.meta?.backend_id === 'csf' ? mask & 3 : 0;
  if (!routeCurrent) mask &= ~8;
  if (!vtkVehicleCurrent) mask &= ~16;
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
  if (!navView) return null;
  const { meta } = navView;
  const w_m = meta.cols * meta.resolution;
  const h_m = meta.rows * meta.resolution;
  const rect = cvNav.getBoundingClientRect();
  const pad = 24 * cvNav.width / Math.max(rect.width, 1);
  if (!navCamera) navCamera = {
    centerX: meta.origin_x + w_m / 2,
    centerY: meta.origin_y + h_m / 2,
    zoom: 1,
  };
  const scale = navCamera.zoom * Math.max(1e-6, Math.min(
    (cvNav.width - 2 * pad) / Math.max(w_m, 1e-6),
    (cvNav.height - 2 * pad) / Math.max(h_m, 1e-6)
  ));
  const ox = cvNav.width / 2 - (navCamera.centerX - meta.origin_x) * scale;
  const oy = cvNav.height / 2 - (meta.origin_y + h_m - navCamera.centerY) * scale;
  return { scale, ox, oy, w_m, h_m, origin_x: meta.origin_x, origin_y: meta.origin_y };
}

function worldToPix(x, y) {
  const t = T || computeTransform();
  if (!t) return [0, 0];
  return [
    t.ox + (x - t.origin_x) * t.scale,
    t.oy + (t.h_m - (y - t.origin_y)) * t.scale,
  ];
}

function cssToWorldNav(cssX, cssY) {
  const t = T || computeTransform();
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
  $('planHint').textContent = running ? '正在计算，请等待任务完成。'
    : nativeView ? '当前为原生算法输出，不含车辆代价地图、整车预检或路径规划；请点击“构建代价地图”回到定制导航。'
    : !$('pcd').value ? '先选择 PCD 并构建代价地图，再设置路径点。'
    : mapNeedsRebuild ? '建图参数已变化，当前显示为旧地图。请重新构建；开始规划也会先重建。'
    : !start || !goal ? `待设置${!start && !goal ? '起点和终点' : !start ? '起点' : '终点'}；${precheckMessage || '可在地图上点选或输入坐标。'}`
    : precheckMessage ? precheckMessage
    : `起终点已设置 · ${viaCount} 个中间点。点击顶部“开始路径规划”。`;
}

function pathPointsChanged() {
  clearRoute();
  scheduleWaypointCheck();
  drawNav();
  // 修改点位后，旧规划结果或缺点提示已经过期。
  $('statusNav').textContent = $('planHint').textContent;
}

function drawWaypointChecks() {
  if (mapNeedsRebuild) return;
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
    ctxNav.lineWidth = 2 * devicePixelRatio;
    ctxNav.setLineDash(dashed ? [5 * devicePixelRatio, 4 * devicePixelRatio] : []);
    ctxNav.stroke();
    const [cx, cy] = worldToPix(pose.x, pose.y);
    const [fx, fy] = worldToPix(pose.x + co * halfLength, pose.y + si * halfLength);
    ctxNav.beginPath(); ctxNav.moveTo(cx, cy); ctxNav.lineTo(fx, fy); ctxNav.stroke();
  };
  ctxNav.save();
  for (const check of waypointChecks) {
    ctxNav.fillStyle = '#ff3c63';
    for (const [row, col] of check.blocked_cells || []) {
      const m = navView.meta;
      const [x, y] = worldToPix(m.origin_x + col * m.resolution, m.origin_y + (row + 1) * m.resolution);
      ctxNav.fillRect(x, y, m.resolution * T.scale, m.resolution * T.scale);
    }
    footprint(check.requested, check.requested_valid ? '#62c9ff' : '#ff3c63', false);
    if (check.valid && !check.requested_valid) footprint(check.accepted, '#62c9ff', true);
  }
  ctxNav.restore();
}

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
  if (!$('showCompletion').checked || !navView.groundCompletions?.length) return;
  const m = navView.meta;
  ctxNav.save();
  ctxNav.globalAlpha = 0.85;
  for (const record of navView.groundCompletions) {
    const index = record.index;
    if (!Number.isInteger(index) || index < 0 || index >= m.rows * m.cols) continue;
    const base = (navView.baseRegion || navView.region)?.[index] ?? 5;
    const layers = navView.layerMask?.[index] ?? (1 << base);
    if (visibleRegion(layers, visible) < 0) continue;
    const kind = navView.completionKind?.[index] ?? record.kind;
    if (kind !== 1 && kind !== 2) continue;
    const row = Math.floor(index / m.cols), col = index % m.cols;
    const [x, y] = worldToPix(m.origin_x + col * m.resolution, m.origin_y + (row + 1) * m.resolution);
    ctxNav.fillStyle = kind === 1 ? '#39cbd5' : '#ffd75a';
    ctxNav.fillRect(x, y, m.resolution * T.scale, m.resolution * T.scale);
  }
  ctxNav.restore();
}

function drawNav() {
  updatePlanHint();
  ctxNav.setTransform(1, 0, 0, 1, 0, 0);
  ctxNav.fillStyle = '#0d1014';
  ctxNav.fillRect(0, 0, cvNav.width, cvNav.height);
  if (!navView) {
    ctxNav.save();
    ctxNav.fillStyle = '#9aafc4';
    ctxNav.font = `${14 * devicePixelRatio}px "Microsoft YaHei", sans-serif`;
    ctxNav.textAlign = 'center';
    ctxNav.fillText(running ? '正在计算，请查看底部运行状态'
      : nativeView ? '原生算法输出已在“内嵌 VTK · 阶段验证”显示，不是车辆代价地图'
      : '选择 PCD 文件，然后点击顶部“构建代价地图”', cvNav.width / 2, cvNav.height / 2);
    ctxNav.restore();
    return;
  }
  T = computeTransform();
  const { rows, cols, path } = navView;
  const baseRegion = navView.baseRegion || navView.region;
  const inflated = navView.inflated || [];
  const visible = regionMask();
  const img = ctxNav.createImageData(cols, rows);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const cell = r * cols + c;
      const base = baseRegion[cell] ?? 5;
      const layers = navView.layerMask?.[cell] ?? ((1 << base) | (inflated[cell] ? 1 << 4 : 0));
      const region = visibleRegion(layers, visible);
      const [R, G, B] = region >= 0 ? regionColor(region) : [13, 16, 20];
      const ir = rows - 1 - r;
      const i = (ir * cols + c) * 4;
      img.data[i] = R; img.data[i + 1] = G; img.data[i + 2] = B; img.data[i + 3] = 255;
    }
  }
  const off = document.createElement('canvas');
  off.width = cols;
  off.height = rows;
  off.getContext('2d').putImageData(img, 0, 0);
  const dw = cols * navView.meta.resolution * T.scale;
  const dh = rows * navView.meta.resolution * T.scale;
  ctxNav.imageSmoothingEnabled = false;
  ctxNav.drawImage(off, T.ox, T.oy, dw, dh);
  drawGroundCompletions(visible);
  if (path && path.length) {
    ctxNav.beginPath();
    path.forEach((p, i) => {
      const [x, y] = worldToPix(p.x, p.y);
      if (!i) ctxNav.moveTo(x, y); else ctxNav.lineTo(x, y);
    });
    ctxNav.strokeStyle = '#ff6b3d';
    ctxNav.lineWidth = 2 * devicePixelRatio;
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

cvNav.addEventListener('click', (ev) => {
  if (navSuppressClick) { navSuppressClick = false; return; }
  if (!navView || running) { log('请先完成代价地图生成'); return; }
  const rect = cvNav.getBoundingClientRect();
  const [x, y] = cssToWorldNav(ev.clientX - rect.left, ev.clientY - rect.top);
  const m = navView.meta;
  const c = Math.floor((x - m.origin_x) / m.resolution);
  const r = Math.floor((y - m.origin_y) / m.resolution);
  if (c < 0 || r < 0 || c >= m.cols || r >= m.rows) { log('点选位置在地图之外'); return; }
  const text = `${x},${y}`;
  const mode = $('pickMode').value;
  if (mode === 'via') $('via').value = [$('via').value.trim(), text].filter(Boolean).join('\n');
  else $(mode).value = text;
  if (mode === 'start') $('pickMode').value = 'goal';
  if (mode === 'inspect') inspectChanged();
  else pathPointsChanged();
  const role = mode === 'start' ? '起点' : mode === 'goal' ? '终点'
    : mode === 'via' ? `中间点 ${$('via').value.trim().split(/\n/).length}` : '车高检查';
  if (mapNeedsRebuild) { log(`${role}选中 ${text}；当前地图参数已过期，请重建后检查整车。`); return; }
  const g = m.ground_z[r * m.cols + c];
  const hasGround = Number.isFinite(g);
  const vehicle = $('veh').value.split(',').map(Number);
  const height = Number.isFinite(vehicle[2]) ? vehicle[2] : m.vehicle_height;
  const headroom = Number.isFinite(vehicle[3]) ? vehicle[3] : m.headroom;
  log(`${role}选中 ${text} | 地面 ${hasGround ? g.toFixed(3) + ' m' : '未知'} | 固定车高 ${height} m | 车顶 ${hasGround ? (g + height).toFixed(3) + ' m' : '未知'} | 顶部检查高度（含余量）${hasGround && Number.isFinite(headroom) ? (g + height + headroom).toFixed(3) + ' m' : '未知'}`);
  const ceiling = m.ceiling_z[r * m.cols + c];
  const known = navView.ceilingKnown?.[r * m.cols + c];
  const cell = r * m.cols + c;
  const completion = navView.groundCompletions?.find(record => record.index === cell);
  const completionKind = navView.completionKind?.[cell] ?? completion?.kind ?? 0;
  const groundSource = completionKind === 1 ? '真实近地点回收（高程取局部面）'
    : completionKind === 2 ? '无点孔洞补全（高程为局部面推断）'
    : hasGround ? '原有局部面支撑（未做孔洞补全）' : '无可靠地面支撑（未补全）';
  log(`地面来源：${groundSource}`);
  if (completion) {
    if (completion.observed_point?.length === 3) {
      log(`回收的真实近地点：(${completion.observed_point.map(value => value.toFixed(3)).join(', ')}) m`);
    }
    const sources = (completion.source_cells || []).map(index => `(${Math.floor(index / m.cols)},${index % m.cols})`).join('、');
    log(`补全来源格（行,列）：${sources || '未记录'} | 原地面：${Number.isFinite(completion.original_ground_z) ? completion.original_ground_z.toFixed(3) + ' m' : '未知'}`);
    const error = completion.max_prediction_error, distance = completion.max_support_distance;
    log(`最大预测误差：${Number.isFinite(error) ? error.toFixed(3) + ' m' : '未记录'} | 最远支撑距离：${Number.isFinite(distance) ? distance.toFixed(3) + ' m' : '未记录'}`);
  }
  const reference = m.reference_ground_z?.[r * m.cols + c];
  log(`实体占据：${navView.occupied?.[r * m.cols + c] ? '已观测' : '无'} | 障碍分类参考地面：${Number.isFinite(reference) ? reference.toFixed(3) + ' m' : '待定'} | 当前单格阻挡：${navView.lethal?.[r * m.cols + c] ? '是' : '否'}（不代表整车可通行，须整车预检）`);
  const ceilingDescription = known === 3 ? '推断开放（来自周边支撑格，非本格净空观测）'
    : known === 4 && Number.isFinite(ceiling) ? `推断有限顶面 ${ceiling.toFixed(3)} m（非本格净空观测）`
    : known === 1 ? '开放，未检测到顶部实体（原有地面支撑格）'
    : known === 2 && Number.isFinite(ceiling) ? `有限，最近非地面点 ${ceiling.toFixed(3)} m` : '未知';
  log(`当前单格顶部：${ceilingDescription} | 代价 ${m.cost[r * m.cols + c]}`);
  const layers = navView.layerMask?.[r * m.cols + c];
  if (layers !== undefined) {
    const names = ['空闲', '致命', '低障', '高空实体', '膨胀', '未确定空间', '地形超限', '已占据·高度待定'];
    log(`该格同时存在：${names.filter((_, i) => layers & (1 << i)).join('、') || '无已分类层'}`);
    if (navView.unclassified?.[r * m.cols + c]) log('该格观测到未定高度实体，保持不可通行');
  }
});

cvNav.addEventListener('pointerdown', (event) => {
  if (!navView || running || (event.button !== 0 && event.button !== 1)) return;
  navSuppressClick = false;
  navPointer = {
    id: event.pointerId, pan: event.button === 1 || event.shiftKey,
    startX: event.clientX, startY: event.clientY,
    x: event.clientX, y: event.clientY,
  };
  if (navPointer.pan) event.preventDefault();
  if (typeof cvNav.setPointerCapture === 'function') cvNav.setPointerCapture(event.pointerId);
});
cvNav.addEventListener('pointermove', (event) => {
  if (!navPointer || navPointer.id !== event.pointerId || running) return;
  const dx = event.clientX - navPointer.x;
  const dy = event.clientY - navPointer.y;
  navPointer.x = event.clientX;
  navPointer.y = event.clientY;
  if (Math.hypot(event.clientX - navPointer.startX, event.clientY - navPointer.startY) > 4) {
    navSuppressClick = true;
  }
  if (!navPointer.pan || !navSuppressClick) return;
  const rect = cvNav.getBoundingClientRect();
  navCamera.centerX -= dx * cvNav.width / Math.max(rect.width, 1) / T.scale;
  navCamera.centerY += dy * cvNav.height / Math.max(rect.height, 1) / T.scale;
  drawNav();
});
function endNavPointer(event) {
  if (!navPointer || event.pointerId !== navPointer.id) return;
  if (navPointer.pan || event.type === 'pointercancel') navSuppressClick = true;
  if (typeof cvNav.releasePointerCapture === 'function') cvNav.releasePointerCapture(event.pointerId);
  navPointer = null;
}
cvNav.addEventListener('pointerup', endNavPointer);
cvNav.addEventListener('pointercancel', endNavPointer);
cvNav.addEventListener('wheel', (event) => {
  if (!navView || running) return;
  event.preventDefault();
  const rect = cvNav.getBoundingClientRect();
  const x = event.clientX - rect.left;
  const y = event.clientY - rect.top;
  const before = cssToWorldNav(x, y);
  const delta = event.deltaY * (event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? rect.height : 1);
  navCamera.zoom = Math.max(0.2, Math.min(64, navCamera.zoom * Math.exp(-delta * 0.0015)));
  T = computeTransform();
  const after = cssToWorldNav(x, y);
  navCamera.centerX += before[0] - after[0];
  navCamera.centerY += before[1] - after[1];
  drawNav();
}, { passive: false });
if ($('btnNavFit')) $('btnNavFit').onclick = () => { navCamera = null; drawNav(); };
$('showCompletion').addEventListener('change', drawNav);
function inspectChanged() {
  vtkVehicleCurrent = false;
  drawNav();
  requestVtkView();
}
for (const id of ['start', 'goal', 'via', 'inspect']) {
  $(id).addEventListener('input', id === 'inspect' ? inspectChanged : pathPointsChanged);
}
function mapParametersChanged() {
  vtkVehicleCurrent = false;
  mapNeedsRebuild = !!navView;
  pathPointsChanged();
}
for (const id of ['roi', ...mapParameterIds]) {
  $(id).addEventListener(id === 'groundBackend' ? 'change' : 'input', () => {
    if (id === 'groundBackend') updateGroundBackendControls();
    mapParametersChanged();
  });
}
for (const id of mapCheckIds) $(id).addEventListener('change', mapParametersChanged);
for (const id of ['margin', 'radius', 'planner', 'reverse', 'smooth']) {
  $(id).addEventListener(id === 'planner' || id === 'reverse' || id === 'smooth' ? 'change' : 'input', pathPointsChanged);
}
function vehicleParametersChanged() {
  vtkVehicleCurrent = false;
  const [, , height, headroom] = $('veh').value.split(',').map(Number);
  if (navView && (height !== navView.meta.vehicle_height || headroom !== navView.meta.headroom)) mapNeedsRebuild = true;
  pathPointsChanged();
}
$('veh').addEventListener('input', vehicleParametersChanged);

// ---- 内嵌 VTK 离屏帧 ----
function hasVtkSession() {
  return !!(navView || nativeView);
}

function updateNativeStageControls() {
  const stage = $('stageSel');
  if (!stage || !stage.options) return;
  const allowed = nativeView?.stages;
  for (const option of stage.options) option.disabled = !!allowed && !allowed.includes(option.value);
  if (allowed && !allowed.includes(stage.value)) stage.value = allowed[0] || 'raw';
}

function canVtk() {
  return !!(window.pcdnav && typeof window.pcdnav.vtkCommand === 'function');
}

function stageName() {
  const stage = $('stageSel');
  return stage && stage.selectedOptions && stage.selectedOptions[0]
    ? stage.selectedOptions[0].text : 'VTK';
}

function vtkDimensions() {
  const rect = cvDbg.getBoundingClientRect();
  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));
  return [
    clamp(Math.round(rect.width || 0), 320, 1920),
    clamp(Math.round(rect.height || 0), 240, 1080),
  ];
}

function viewCommand() {
  const [width, height] = vtkDimensions();
  return `view ${$('stageSel').value} ${regionMask()} ${overlayMask()} ${width} ${height}`;
}

function showVtkFrame(frame) {
  if (!hasVtkSession() || !frame || typeof frame.image !== 'string') return;
  const generation = Number(frame.generation);
  if (Number.isSafeInteger(generation)) {
    if (generation < vtkFrameGeneration) return;
    if (generation > vtkFrameGeneration) vtkFrameSequence = -1;
    vtkFrameGeneration = generation;
  }
  const sequence = Number(frame.sequence);
  if (Number.isFinite(sequence) && sequence < vtkFrameSequence) return;
  if (Number.isFinite(sequence)) vtkFrameSequence = sequence;
  cvDbg.src = frame.image;
  $('stageInfo').textContent = `${stageName()}：已显示 VTK 帧${Number.isFinite(sequence) ? ` #${sequence}` : ''}`;
}

function clearVtk() {
  // 已关闭会话的异步返回不能覆盖新会话的画面或错误状态。
  ++vtkRequestEpoch;
  vtkNeedView = false;
  vtkDirect = null;
  vtkDrag = null;
  vtkWheel = 0;
  vtkFrameSequence = -1;
  if (typeof cvDbg.removeAttribute === 'function') cvDbg.removeAttribute('src');
  else cvDbg.src = '';
  $('stageInfo').textContent = '未加载';
}

function scheduleVtk() {
  if (!hasVtkSession() || !canVtk() || vtkScheduled || vtkBusy) return;
  if (typeof window.requestAnimationFrame === 'function') {
    vtkScheduled = true;
    window.requestAnimationFrame(() => { vtkScheduled = false; flushVtk(); });
  } else {
    flushVtk();
  }
}

function flushVtk() {
  vtkScheduled = false;
  if (!hasVtkSession() || !canVtk() || vtkBusy) return;
  let command = vtkDirect;
  vtkDirect = null;
  if (!command && vtkNeedView) {
    vtkNeedView = false;
    command = viewCommand();
  }
  if (!command && vtkWheel) {
    const delta = vtkWheel;
    vtkWheel = 0;
    command = `wheel ${delta.toFixed(2)}`;
  }
  if (!command && vtkDrag) {
    const drag = vtkDrag;
    vtkDrag = null;
    command = `drag ${drag.mode} ${drag.dx.toFixed(2)} ${drag.dy.toFixed(2)}`;
  }
  if (!command) return;
  vtkBusy = true;
  const requestEpoch = vtkRequestEpoch;
  Promise.resolve(window.pcdnav.vtkCommand(command))
    .then((frame) => { if (requestEpoch === vtkRequestEpoch) showVtkFrame(frame); })
    .catch((error) => {
      if (requestEpoch === vtkRequestEpoch) $('stageInfo').textContent = `VTK 视图失败：${error.message || error}`;
    })
    .finally(() => {
      vtkBusy = false;
      if (vtkDirect || vtkNeedView || vtkWheel || vtkDrag) scheduleVtk();
    });
}

function requestVtkView() {
  if (!hasVtkSession()) {
    if (!stages) $('stageInfo').textContent = '未加载';
    return;
  }
  if (!canVtk()) {
    $('stageInfo').textContent = '等待 VTK 离屏视图准备';
    return;
  }
  vtkNeedView = true;
  scheduleVtk();
}

function sendVtk(command) {
  if (!hasVtkSession() || !canVtk()) return;
  vtkDirect = command;
  scheduleVtk();
}

function queueVtkDrag(mode, dx, dy) {
  if (!Number.isFinite(dx) || !Number.isFinite(dy) || (!dx && !dy)) return;
  if (!vtkDrag || vtkDrag.mode !== mode) vtkDrag = { mode, dx: 0, dy: 0 };
  vtkDrag.dx = Math.max(-1000, Math.min(1000, vtkDrag.dx + dx));
  vtkDrag.dy = Math.max(-1000, Math.min(1000, vtkDrag.dy + dy));
  scheduleVtk();
}

function queueVtkWheel(delta) {
  if (!Number.isFinite(delta) || !delta) return;
  vtkWheel = Math.max(-1000, Math.min(1000, vtkWheel + delta));
  scheduleVtk();
}

function drawDebug() {
  requestVtkView();
}

if (window.pcdnav && typeof window.pcdnav.onVtkFrame === 'function') {
  window.pcdnav.onVtkFrame(showVtkFrame);
}

$('stageSel').onchange = drawDebug;
document.querySelectorAll('[data-region],[data-overlay]').forEach((input) => {
  input.addEventListener('change', () => { drawNav(); requestVtkView(); });
});
if ($('vtkTop')) $('vtkTop').onclick = () => { $('stageSel').value = 'top'; requestVtkView(); scheduleSettingsSave(); };
if ($('vtkReset')) $('vtkReset').onclick = () => sendVtk('reset');

cvDbg.addEventListener('pointerdown', (event) => {
  if (!hasVtkSession() || !canVtk()) return;
  const mode = event.button === 1 || (event.button === 0 && event.shiftKey) ? 'pan'
    : event.button === 2 ? 'zoom' : event.button === 0 ? 'rotate' : null;
  if (!mode) return;
  event.preventDefault();
  vtkPointer = { id: event.pointerId, mode, x: event.clientX, y: event.clientY };
  if (typeof cvDbg.setPointerCapture === 'function') cvDbg.setPointerCapture(event.pointerId);
});
cvDbg.addEventListener('pointermove', (event) => {
  if (!vtkPointer || event.pointerId !== vtkPointer.id) return;
  const dx = event.clientX - vtkPointer.x;
  const dy = event.clientY - vtkPointer.y;
  vtkPointer.x = event.clientX;
  vtkPointer.y = event.clientY;
  queueVtkDrag(vtkPointer.mode, dx, dy);
});
function endVtkPointer(event) {
  if (!vtkPointer || event.pointerId !== vtkPointer.id) return;
  if (typeof cvDbg.releasePointerCapture === 'function') cvDbg.releasePointerCapture(event.pointerId);
  vtkPointer = null;
}
cvDbg.addEventListener('pointerup', endVtkPointer);
cvDbg.addEventListener('pointercancel', endVtkPointer);
cvDbg.addEventListener('contextmenu', (event) => event.preventDefault());
cvDbg.addEventListener('wheel', (event) => {
  if (!hasVtkSession() || !canVtk()) return;
  event.preventDefault();
  queueVtkWheel(event.deltaY);
}, { passive: false });

if (typeof ResizeObserver === 'function') {
  // 日志展开或布局变化也会改变画布尺寸，保持点选坐标与显示一致。
  new ResizeObserver(resizeAll).observe(cvNav);
  new ResizeObserver(() => requestVtkView()).observe(cvDbg);
}

// ---- 运行 ----
async function run(useAuto = false, costmapOnly = false) {
  if (running) return;
  const pcd = $('pcd').value;
  if (!pcd) {
    log('请先选择 PCD');
    $('statusNav').textContent = '请先选择 PCD 文件，再构建地图或规划路径';
    return;
  }
  if (!useAuto && !costmapOnly && (!$('start').value.trim() || !$('goal').value.trim())) {
    log('手动规划需要起点和终点，请先在地图点选或填写坐标');
    $('statusNav').textContent = '请设置手动规划的起点和终点';
    return;
  }
  if (nativeView) {
    // 原生输出没有车辆代价层，回到定制流程前必须清空它，不能复用或覆盖路径会话。
    nativeView = null;
    stages = null;
    updateNativeStageControls();
    updateNativeLayerControls();
    clearVtk();
  }
  const controls = [...document.querySelectorAll('button,input,select,textarea')]
    .map((element) => [element, element.disabled]);
  running = true;
  establishedInspect = '';
  vtkVehicleCurrent = false;
  navPointer = null;
  invalidateChecks();
  clearRoute();
  drawNav();
  controls.forEach(([element]) => { element.disabled = true; });
  const actionButton = $(costmapOnly ? 'btnBuild' : useAuto ? 'btnAuto' : 'btnRun');
  const actionLabel = actionButton.textContent;
  actionButton.textContent = costmapOnly ? '构建中…' : '规划中…';
  const progress = costmapOnly ? '正在构建离线代价地图…'
    : '正在检查地图参数并规划路径；参数一致时复用已建地图…';
  $('statusNav').textContent = progress;
  log(progress);
  try {
    const options = collectPipelineOptions(useAuto, costmapOnly);
    const r = await window.pcdnav.runPipeline(options);
    if (!r.payload) log(r.log || '未生成结果');
    if (!r.ok) $('logPanel').open = true;
    if (r.payload) {
      navView = r.payload;
      nativeView = null;
      updateNativeStageControls();
      updateNativeLayerControls();
      stages = r.stages;
      updateBackendResult(navView.meta);
      mapNeedsRebuild = false;
      routeCurrent = true;
      // 原生 CLI 在导出前验证 inspect；即使规划失败，有结果也说明独立检查车体已建立。
      establishedInspect = options.inspect || '';
      vtkVehicleCurrent = true;
      if (navView.result?.checks?.length) {
        const roles = useAuto ? ['自动起点', ...options.via.map((_, i) => `中间点 ${i + 1}`), '自动终点'] : waypointRoles(options);
        showWaypointChecks(navView.result.checks, roles);
      }
      T = computeTransform();
      drawNav();
      drawDebug();
      const m = navView.meta;
      if (!useAuto && !costmapOnly) {
        const requested = [
          ['起点', $('start').value],
          ...$('via').value.split(/\n/).map((text) => text.trim()).filter(Boolean)
            .map((text, index) => [`中间点 ${index + 1}`, text]),
          ['终点', $('goal').value],
        ];
        (navView.result?.waypoints || []).forEach((point, index) => {
          if (!requested[index]) return;
          const [label, text] = requested[index];
          const [x, y] = text.split(',').map(Number);
          const offset = Math.hypot(point.x - x, point.y - y);
          if (Number.isFinite(offset) && offset > 0.001) {
            log(`${label}吸附：请求 (${x.toFixed(6)}, ${y.toFixed(6)}) → 预检候选 (${point.x.toFixed(6)}, ${point.y.toFixed(6)})，偏移 ${offset.toFixed(3)} m`);
          }
        });
      }
      $('statusNav').textContent =
        `${r.ok ? '成功' : '失败'}：${navView.result.message} | ${r.reusedMap ? '复用已建地图' : '地图已构建'} ${m.rows}×${m.cols}@${m.resolution}m | 路径 ${m.path_count} 点 / ${m.path_length.toFixed(1)} m`;
      const failed = navView.result.failed_waypoint;
      if (Number.isInteger(failed) && failed >= 0) {
        const label = checkRoles[failed] || `路径点 ${failed + 1}`;
        log(`失败点：${label}；${navView.result.message}`);
      }
      const segment = navView.result.failed_segment;
      if (Number.isInteger(segment) && segment >= 0) {
        const section = `${checkRoles[segment] || `路径点 ${segment + 1}`} → ${checkRoles[segment + 1] || `路径点 ${segment + 2}`}`;
        log(`失败路段：${section}；点位可放置不代表路段可达。`);
        precheckMessage = `${section}规划失败；点位可放置不代表路段可达。`;
      } else if (!costmapOnly && r.ok) {
        precheckMessage = '路径规划成功；修改点位后会清除旧路线并重新检查。';
      }
      log(`结果保存在 ${r.exportDir}`);
    } else {
      $('statusNav').textContent = `失败：${r.message || r.log || '未生成结果'}${navView ? '；保留地图，可调整路径点后重试' : ''}`;
    }
  } catch (error) {
    log(`运行失败：${error.message}`);
    $('statusNav').textContent = `失败：${error.message}${navView ? '；保留地图，可调整路径点后重试' : ''}`;
    $('logPanel').open = true;
  } finally {
    running = false;
    actionButton.textContent = actionLabel;
    controls.forEach(([element, disabled]) => { element.disabled = disabled; });
    updateNativeOutputAvailability();
    if (costmapOnly && navView && !mapNeedsRebuild) scheduleWaypointCheck();
    updatePlanHint();
  }
}

async function runNativeOutput() {
  if (running) return;
  const pcd = $('pcd').value;
  const backend = $('groundBackend').value;
  if (!pcd) {
    log('原生算法输出需要先选择 PCD');
    $('statusNav').textContent = '请先选择 PCD 文件，再查看原生算法输出';
    return;
  }
  if (!['grid_map', 'csf'].includes(backend)) {
    log('原生算法输出仅支持 grid_map 或 CSF');
    $('statusNav').textContent = '原生算法输出仅支持 grid_map 或 CSF 后端';
    return;
  }
  const controls = [...document.querySelectorAll('button,input,select,textarea')]
    .map((element) => [element, element.disabled]);
  // 原生会话不允许保留旧代价地图或路径，避免误以为可以规划。
  navView = null;
  nativeView = null;
  stages = null;
  T = null;
  navCamera = null;
  navPointer = null;
  navSuppressClick = false;
  invalidateChecks();
  mapNeedsRebuild = false;
  routeCurrent = false;
  vtkVehicleCurrent = false;
  establishedInspect = '';
  for (const id of ['start', 'goal', 'via', 'inspect']) $(id).value = '';
  updateBackendResult(null);
  updateNativeStageControls();
  clearVtk();
  running = true;
  drawNav();
  controls.forEach(([element]) => { element.disabled = true; });
  const button = $('btnNativeOutput');
  const label = button.textContent;
  button.textContent = '原生输出中…';
  $('statusNav').textContent = '正在运行原生算法官方默认参数；不会构建车辆代价地图、预检或路径规划…';
  log(`正在运行 ${groundBackends[backend]} 原生算法输出；完整 PCD、官方默认参数，不使用项目参数、ROI 或路径点。`);
  try {
    const result = await window.pcdnav.runPipeline({
      pcd,
      embeddedView: true,
      nativeOutput: true,
      groundBackend: backend,
    });
    if (!result.ok || !result.nativeOutput || !result.nativeMeta || !Array.isArray(result.nativeStages)) {
      throw new Error(result.message || result.log || '未生成有效原生算法输出');
    }
    nativeView = { meta: result.nativeMeta, stages: result.nativeStages };
    updateNativeStageControls();
    updateNativeLayerControls();
    $('stageSel').value = backend === 'grid_map' ? 'terrain' : 'segmentation';
    updateNativeResult(nativeView.meta);
    $('statusNav').textContent = `原生算法输出完成：${nativeView.meta.backend_label}；固定官方默认参数，非车辆代价地图，不支持预检或路径规划`;
    log(`原生结果保存在 ${result.exportDir}`);
    activatePanel('dbg');
    requestVtkView();
  } catch (error) {
    $('logPanel').open = true;
    $('statusNav').textContent = `原生算法输出失败：${error.message || error}`;
    log(`原生算法输出失败：${error.message || error}`);
  } finally {
    running = false;
    button.textContent = label;
    controls.forEach(([element, disabled]) => { element.disabled = disabled; });
    updateNativeOutputAvailability();
    updatePlanHint();
  }
}

$('btnPick').onclick = async () => {
  const p = await window.pcdnav.pickPcd();
  if (!p) return;
  $('pcd').value = p;
  $('pcd').title = p;
  $('mapName').textContent = '当前地图：' + p.split(/[\\/]/).pop();
  updateBackendResult(null);
  navView = null;
  nativeView = null;
  stages = null;
  T = null;
  navCamera = null;
  navPointer = null;
  navSuppressClick = false;
  invalidateChecks();
  mapNeedsRebuild = false;
  routeCurrent = true;
  establishedInspect = '';
  vtkVehicleCurrent = true;
  updateNativeStageControls();
  updateNativeLayerControls();
  updateNativeOutputAvailability();
  clearVtk();
  for (const id of ['start', 'goal', 'via', 'inspect', 'roi']) $(id).value = '';
  $('pickMode').value = 'start';
  drawNav();
  $('statusNav').textContent = '已选择地图，请生成代价地图';
  log('地图: ' + p);
};
$('btnRun').onclick = () => run(false);
$('btnBuild').onclick = () => run(false, true);
$('btnNativeOutput').onclick = runNativeOutput;
$('btnAuto').onclick = () => { $('start').value = ''; $('goal').value = ''; run(true); };
$('btnVtk').onclick = async () => {
  if (!hasVtkSession()) await run(false, true);
  if (hasVtkSession()) activatePanel('dbg');
};
$('btnViaUndo').onclick = () => { const lines = $('via').value.trim().split(/\n/); lines.pop(); $('via').value = lines.join('\n'); pathPointsChanged(); };
$('btnViaClear').onclick = () => { $('via').value = ''; pathPointsChanged(); };
$('btnSave').onclick = async () => {
  try {
    const p = await window.pcdnav.saveMap();
    log(p ? `已保存：${p}` : '请先生成地图，或已取消保存');
  } catch (error) { log(`保存失败：${error.message}`); }
};
window.pcdnav.onLog((text) => {
  $('log').textContent += text;
  $('log').scrollTop = $('log').scrollHeight;
});
$('logPanel').addEventListener('toggle', () => {
  if ($('logPanel').open) $('log').scrollTop = $('log').scrollHeight;
});

// 默认值直接取 HTML 初始控件，地图坐标、运行状态和相机不进入通用配置。
updateGroundBackendControls();
const settingsDefaults = collectSettings();
for (const id of settingValueIds) $(id).addEventListener(
  id === 'planner' || id === 'stageSel' || id === 'groundBackend' ? 'change' : 'input', scheduleSettingsSave);
for (const id of settingCheckIds) $(id).addEventListener('change', scheduleSettingsSave);
for (const id of settingDetailIds) $(id).addEventListener('toggle', scheduleSettingsSave);
document.querySelectorAll('[data-region],[data-overlay]').forEach(input => input.addEventListener('change', scheduleSettingsSave));
$('btnDefaults').onclick = () => {
  if (running || !settingsReady) return;
  const previous = collectSettings();
  settingsReady = false;
  applySettings(settingsDefaults);
  settingsReady = true;
  if (mapParameterIds.some(id => previous.values[id] !== settingsDefaults.values[id]) ||
      mapCheckIds.some(id => previous.checks[id] !== settingsDefaults.checks[id])) mapParametersChanged();
  else if (previous.values.veh !== settingsDefaults.values.veh) vehicleParametersChanged();
  else if (['radius', 'margin', 'planner'].some(id => previous.values[id] !== settingsDefaults.values[id]) ||
           ['reverse', 'smooth'].some(id => previous.checks[id] !== settingsDefaults.checks[id])) pathPointsChanged();
  else { drawNav(); requestVtkView(); }
  return saveSettingsSnapshot(collectSettings());
};
const settingsInitialized = initializeSettings();
if (typeof window.pcdnav.onSettingsFlush === 'function') {
  window.pcdnav.onSettingsFlush(async () => {
    await settingsInitialized;
    if (!settingsReady) return;
    // 关闭时现场读取，包含仍在焦点中、尚未触发 change 的最后一次输入。
    return saveSettingsSnapshot(collectSettings(), true);
  });
}
