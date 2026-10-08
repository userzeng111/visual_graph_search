(() => {
  const api = globalThis.PcdNavMVC || (globalThis.PcdNavMVC = {});
  api.createController = ({ model, view, bridge = globalThis.window?.pcdnav,
    document = globalThis.document, window = globalThis.window } = {}) => {
    if (!model || !view || !bridge) throw new Error('创建控制器需要Model、View和应用接口');
    const state = model.state;
    const $ = view.get;
    const cvNav = view.cvNav, ctxNav = cvNav.getContext('2d'), cvDbg = view.cvDbg;
    const pipeline = globalThis.PcdNavPipeline;
    if (!pipeline) throw new Error('缺少共享建图参数定义');
    let checkTimer = null, settingsTimer = null, settingsLastSnapshot = '', settingsSaveTail = Promise.resolve();
    let settingsInitialized = null;
    let pipelineLogBuffer = '', runSequence = 0, activePlanningElapsedMs = null;
const groundBackends = {
  local: '自实现局部平面',
  grid_map: 'grid_map 高程',
  csf: 'CSF 地面分离',
};
const mapParameterIds = pipeline.fields.filter(field => field.affectsMap && field.type !== 'boolean').map(field => field.id);
const mapCheckIds = pipeline.fields.filter(field => field.affectsMap && field.type === 'boolean').map(field => field.id);
const settingValueIds = ['veh', 'radius', 'margin', 'planner', 'stageSel', 'vtkPointSize',
  ...pipeline.fields.filter(field => field.persistent && field.type !== 'boolean').map(field => field.id)];
const settingCheckIds = ['reverse', 'smooth', 'showCompletion',
  ...pipeline.fields.filter(field => field.persistent && field.type === 'boolean').map(field => field.id)];
const settingDetailIds = [...pipeline.groups.filter(group => group.collapsible !== false)
  .map(group => `pipeline-stage-${group.id}`), 'vehicleSettings', 'inspectSettings', 'logPanel', 'vtkSettings'];

function collectSettings() {
  model.setFormSnapshot(view.readForm());
  return model.settingsSnapshot();
}
function settingsStatus(message, stateName = '') { view.settingsStatus(message, stateName); }
function applySettings(settings) { view.applySettings(settings); }
function updateGroundBackendControls() { view.updateGroundBackendControls(); }
function updateNativeOutputAvailability() { view.updateNativeOutputAvailability(); }
function updateNativeLayerControls() { view.updateNativeLayerControls(); }
function backendParameterSummary(id, parameters) { return view.backendParameterSummary(id, parameters); }
function updateBackendResult(meta) { view.updateBackendResult(meta); }
function updateNativeResult(meta) { view.updateNativeResult(meta); }
function saveSettingsSnapshot(snapshot, closeAfterSave = false) {
  clearTimeout(settingsTimer);
  const snapshotText = JSON.stringify(snapshot);
  settingsLastSnapshot = snapshotText;
  settingsStatus('正在保存配置…');
  const save = async () => {
    try {
      const result = await bridge.saveSettings(snapshot, closeAfterSave);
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
  if (!state.settingsReady) return;
  const snapshot = collectSettings();
  if (JSON.stringify(snapshot) === settingsLastSnapshot) return;
  clearTimeout(settingsTimer);
  settingsStatus('配置已修改，等待保存…');
  settingsTimer = setTimeout(() => saveSettingsSnapshot(collectSettings()), 350);
}

async function initializeSettings() {
  if (typeof bridge.getSettings !== 'function' || typeof bridge.saveSettings !== 'function') {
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
    const result = await bridge.getSettings();
    if (!result.ok) throw new Error(result.message || '本地配置读取失败');
    applySettings(result.settings || {});
    settingsLastSnapshot = JSON.stringify(collectSettings());
    state.settingsReady = true;
    $('settingsStatus').title = result.path || '';
    settingsStatus(result.warning ? `配置读取提示：${result.warning}` : '配置已读取，修改后自动保存', result.warning ? 'warning' : '');
  } catch (error) {
    settingsStatus(`配置读取失败：${error.message || error}；当前可使用默认参数，未覆盖原配置`, 'error');
  } finally {
    controls.forEach(([element, disabled]) => { element.disabled = disabled; });
    updateGroundBackendControls();
    $('btnDefaults').disabled = !state.settingsReady;
    resizeAll();
  }
}

function collectPipelineOptions(useAuto = false, costmapOnly = false) {
  const validationError = view.validatePipelineForm();
  if (validationError) throw new Error(validationError);
  model.state.pcd = $('pcd').value;
  model.setWaypoints({ start: $('start').value, goal: $('goal').value,
    via: $('via').value, inspect: $('inspect').value });
  model.setFormSnapshot(view.readForm());
  return model.pipelineOptions(useAuto, costmapOnly);
}
function waypointRoles(options) {
  return [options.start && '起点', ...options.via.map((_, i) => `中间点 ${i + 1}`),
    options.goal && '终点'].filter(Boolean);
}

function clearRoute() {
  model.setWaypoints({ start: $('start').value, goal: $('goal').value,
    via: $('via').value, inspect: $('inspect').value });
  model.clearRoute($('inspect').value.trim());
  requestVtkView();
}
function invalidateChecks() {
  const sequence = model.invalidateChecks();
  clearTimeout(checkTimer);
  view.get('waypointStatus').textContent = '';
  return sequence;
}
function showWaypointChecks(checks, roles, writeLog = true) {
  model.setChecks(checks, roles);
  const lines = view.renderWaypointChecks(checks, roles);
  if (writeLog) lines.forEach(line => log('整车预检 · ' + line));
  drawNav();
  if (!state.running) $('statusNav').textContent = $('planHint').textContent;
}
function scheduleWaypointCheck() {
  invalidateChecks();
  if (!state.navView || state.running || typeof bridge.checkWaypoints !== 'function') return;
  let options;
  try { options = collectPipelineOptions(); }
  catch (error) {
    state.precheckMessage = `参数无效：${error.message || error}`;
    $('waypointStatus').textContent = state.precheckMessage;
    updatePlanHint();
    $('statusNav').textContent = $('planHint').textContent;
    return;
  }
  const roles = waypointRoles(options);
  if (!roles.length) return;
  const sequence = state.checkSequence;
  state.precheckMessage = '正在检查整车足迹、局部地面和顶部余量…';
  updatePlanHint();
  checkTimer = setTimeout(async () => {
    try {
      const response = await bridge.checkWaypoints(options);
      if (sequence !== state.checkSequence || state.running) return;
      if (response.ok) {
        state.mapNeedsRebuild = false;
        showWaypointChecks(response.checks || [], roles);
      } else {
        if (response.requiresRebuild) state.mapNeedsRebuild = true;
        state.precheckMessage = response.message || '整车预检失败，请查看参数';
        $('waypointStatus').textContent = state.precheckMessage;
        drawNav();
        $('statusNav').textContent = $('planHint').textContent;
      }
    } catch (error) {
      if (sequence !== state.checkSequence || state.running) return;
      state.precheckMessage = `整车预检失败：${error.message || error}`;
      $('waypointStatus').textContent = state.precheckMessage;
      updatePlanHint();
      $('statusNav').textContent = $('planHint').textContent;
    }
  }, 300);
}

function log(message) { view.log(message); }
function activatePanel(name) { view.activatePanel(name); }

function pathPointsChanged() {
  model.setWaypoints({ start: $('start').value, goal: $('goal').value,
    via: $('via').value, inspect: $('inspect').value });
  clearRoute();
  scheduleWaypointCheck();
  drawNav();
  // 修改点位后，旧规划结果或缺点提示已经过期。
  $('statusNav').textContent = $('planHint').textContent;
}

function lowObstacleCellStatus(index) { return model.lowObstacleCellStatus(index); }
function lowObstaclePlanStatus(result) { return model.lowObstaclePlanStatus(result); }
function resizeAll() { return view.resizeAll(); }
function computeTransform() { return view.computeTransform(); }
function worldToPix(x, y) { return view.worldToPix(x, y); }
function cssToWorldNav(x, y) { return view.cssToWorldNav(x, y); }
function regionMask() { return view.regionMask(); }
function overlayMask() { return view.overlayMask(); }
function updatePlanHint() { return view.updatePlanHint(); }
let lastNavDrawMs = 0;
function drawNav() {
  const started = typeof window.performance?.now === 'function' ? window.performance.now() : Date.now();
  try { return view.drawNav(); }
  finally {
    const ended = typeof window.performance?.now === 'function' ? window.performance.now() : Date.now();
    lastNavDrawMs = Math.max(0, ended - started);
  }
}
function drawDebug() { return view.drawDebug(); }

function showPipelineLog(text) {
  const logNode = $('log');
  logNode.textContent += text;
  logNode.scrollTop = logNode.scrollHeight;
}

function reportPipelineFailure(result, fallback) {
  const returnedLog = typeof result?.log === 'string' ? result.log : '';
  const message = typeof result?.message === 'string' ? result.message : '';
  let shown = false;
  if (returnedLog && !result.logForwarded) {
    handlePipelineLog(returnedLog);
    flushPipelineLog();
    shown = true;
  }
  if (message && (!result.logForwarded || !returnedLog.includes(message))) {
    log(message);
    shown = true;
  }
  if (!shown && !result?.logForwarded) log(fallback);
}

function handlePipelineLogLine(line) {
  const prefix = '@@PIPELINE_STAGE ';
  if (line.startsWith(prefix)) {
    try {
      const record = JSON.parse(line.slice(prefix.length));
      if (record.stage === 'plan' && Number.isFinite(record.elapsed_ms)) activePlanningElapsedMs = record.elapsed_ms;
      const label = view.updatePipelineStage(record);
      if (label && state.running) $('statusNav').textContent = `处理中：${label} · 详细进度见“建图流程”`;
    } catch (_) {
      showPipelineLog('阶段进度记录无效，已跳过显示。\n');
    }
    return true;
  }
  const vtkError = /^@@VTK_ERROR(?:\s+(.*))?$/.exec(line);
  if (vtkError) {
    showPipelineLog(`[VTK 错误] ${vtkError[1] || '视图操作失败'}\n`);
    return true;
  }
  if (line.startsWith('@@')) {
    showPipelineLog('原生程序返回未识别的内部消息，已隐藏协议内容。\n');
    return true;
  }
  return false;
}

function handlePipelineLog(text) {
  const lines = (pipelineLogBuffer + String(text)).split(/\r?\n/);
  pipelineLogBuffer = lines.pop();
  const visible = [];
  for (const line of lines) {
    if (!handlePipelineLogLine(line)) visible.push(`${line}\n`);
  }
  if (visible.length) showPipelineLog(visible.join(''));
}

function flushPipelineLog() {
  if (!pipelineLogBuffer) return;
  const line = pipelineLogBuffer;
  pipelineLogBuffer = '';
  if (!handlePipelineLogLine(line)) showPipelineLog(`${line}\n`);
}

cvNav.addEventListener('click', (ev) => {
  if (state.navSuppressClick) { state.navSuppressClick = false; return; }
  if (!state.navView || state.running) { log('请先完成代价地图生成'); return; }
  const rect = cvNav.getBoundingClientRect();
  const [x, y] = cssToWorldNav(ev.clientX - rect.left, ev.clientY - rect.top);
  const m = state.navView.meta;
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
  if (state.mapNeedsRebuild) { log(`${role}选中 ${text}；当前地图参数已过期，请重建后检查整车。`); return; }
  const cell = r * m.cols + c;
  const g = m.ground_z[cell];
  const hasGround = Number.isFinite(g);
  const vehicle = $('veh').value.split(',').map(Number);
  const height = Number.isFinite(vehicle[2]) ? vehicle[2] : m.vehicle_height;
  const headroom = Number.isFinite(vehicle[3]) ? vehicle[3] : m.headroom;
  log(`${role}选中 ${text} | 地面 ${hasGround ? g.toFixed(3) + ' m' : '未知'} | 固定车高 ${height} m | 车顶 ${hasGround ? (g + height).toFixed(3) + ' m' : '未知'} | 顶部检查高度（含余量）${hasGround && Number.isFinite(headroom) ? (g + height + headroom).toFixed(3) + ' m' : '未知'}`);
  const ceiling = m.ceiling_z[cell];
  const known = state.navView.ceilingKnown?.[cell];
  const completion = state.navView.groundCompletions?.find(record => record.index === cell);
  const completionKind = state.navView.completionKind?.[cell] ?? completion?.kind ?? 0;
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
  const reference = m.reference_ground_z?.[cell];
  const lowStatus = lowObstacleCellStatus(cell);
  log(`实体占据：${state.navView.occupied?.[cell] ? '已观测' : '无'} | 障碍分类参考地面：${Number.isFinite(reference) ? reference.toFixed(3) + ' m' : '待定'} | 单格分类：${lowStatus || (state.navView.lethal?.[cell] ? '硬阻挡' : '未标记为硬阻挡')}（不代表整车可通行，须检查整车足迹）`);
  const ceilingDescription = known === 3 ? '推断开放（来自周边支撑格，非本格净空观测）'
    : known === 4 && Number.isFinite(ceiling) ? `推断有限顶面 ${ceiling.toFixed(3)} m（非本格净空观测）`
    : known === 1 ? '开放，未检测到顶部实体（原有地面支撑格）'
    : known === 2 && Number.isFinite(ceiling) ? `有限，最近非地面点 ${ceiling.toFixed(3)} m` : '未知';
  log(`当前单格顶部：${ceilingDescription} | 代价 ${m.cost[r * m.cols + c]}`);
  const layers = state.navView.layerMask?.[cell];
  if (layers !== undefined) {
    const names = ['空闲', '致命', '低障', '高空实体', '膨胀', '未确定空间', '地形超限', '已占据·高度待定'];
    log(`该格同时存在：${names.filter((_, i) => layers & (1 << i)).join('、') || '无已分类层'}`);
    if (state.navView.unclassified?.[cell]) log('该格观测到未定高度实体，保持不可通行');
  }
});

cvNav.addEventListener('pointerdown', (event) => {
  if (!state.navView || state.running || (event.button !== 0 && event.button !== 1)) return;
  state.navSuppressClick = false;
  state.navPointer = {
    id: event.pointerId, pan: event.button === 1 || event.shiftKey,
    startX: event.clientX, startY: event.clientY,
    x: event.clientX, y: event.clientY,
  };
  if (state.navPointer.pan) event.preventDefault();
  if (typeof cvNav.setPointerCapture === 'function') cvNav.setPointerCapture(event.pointerId);
});
cvNav.addEventListener('pointermove', (event) => {
  if (!state.navPointer || state.navPointer.id !== event.pointerId || state.running) return;
  const dx = event.clientX - state.navPointer.x;
  const dy = event.clientY - state.navPointer.y;
  state.navPointer.x = event.clientX;
  state.navPointer.y = event.clientY;
  if (Math.hypot(event.clientX - state.navPointer.startX, event.clientY - state.navPointer.startY) > 4) {
    state.navSuppressClick = true;
  }
  if (!state.navPointer.pan || !state.navSuppressClick) return;
  const rect = cvNav.getBoundingClientRect();
  state.navCamera.centerX -= dx * cvNav.width / Math.max(rect.width, 1) / state.T.scale;
  state.navCamera.centerY += dy * cvNav.height / Math.max(rect.height, 1) / state.T.scale;
  drawNav();
});
function endNavPointer(event) {
  if (!state.navPointer || event.pointerId !== state.navPointer.id) return;
  if (state.navPointer.pan || event.type === 'pointercancel') state.navSuppressClick = true;
  if (typeof cvNav.releasePointerCapture === 'function') cvNav.releasePointerCapture(event.pointerId);
  state.navPointer = null;
}
cvNav.addEventListener('pointerup', endNavPointer);
cvNav.addEventListener('pointercancel', endNavPointer);
cvNav.addEventListener('wheel', (event) => {
  if (!state.navView || state.running) return;
  event.preventDefault();
  const rect = cvNav.getBoundingClientRect();
  const x = event.clientX - rect.left;
  const y = event.clientY - rect.top;
  const before = cssToWorldNav(x, y);
  const delta = event.deltaY * (event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? rect.height : 1);
  state.navCamera.zoom = Math.max(0.2, Math.min(64, state.navCamera.zoom * Math.exp(-delta * 0.0015)));
  state.T = computeTransform();
  const after = cssToWorldNav(x, y);
  state.navCamera.centerX += before[0] - after[0];
  state.navCamera.centerY += before[1] - after[1];
  drawNav();
}, { passive: false });
if ($('btnNavFit')) $('btnNavFit').onclick = () => { state.navCamera = null; drawNav(); };
$('showCompletion').addEventListener('change', drawNav);
function inspectChanged() {
  state.vtkVehicleCurrent = false;
  drawNav();
  requestVtkView();
}
for (const id of ['start', 'goal', 'via', 'inspect']) {
  $(id).addEventListener('input', id === 'inspect' ? inspectChanged : pathPointsChanged);
}
function mapParametersChanged() {
  model.setWaypoints({ start: $('start').value, goal: $('goal').value,
    via: $('via').value, inspect: $('inspect').value });
  model.markMapParametersChanged(!!state.navView);
  pathPointsChanged();
}
for (const field of pipeline.fields) {
  const id = field.id;
  const event = field.type === 'boolean' || field.type === 'select' ? 'change' : 'input';
  $(id).addEventListener(event, () => {
    view.validatePipelineForm();
    updateGroundBackendControls();
    if (field.affectsMap !== false) mapParametersChanged();
    else if (field.affectsRoute) pathPointsChanged();
  });
}
mapParameterIds.push('roi');
$('roi').addEventListener('input', mapParametersChanged);
for (const id of ['radius', 'planner', 'reverse', 'smooth']) {
  $(id).addEventListener(id === 'planner' || id === 'reverse' || id === 'smooth' ? 'change' : 'input', pathPointsChanged);
}
function marginChanged() {
  if ($('inflate').checked) mapParametersChanged();
  else pathPointsChanged();
}
$('margin').addEventListener('input', marginChanged);
function vehicleParametersChanged() {
  const [, , height, headroom] = $('veh').value.split(',').map(Number);
  model.setWaypoints({ start: $('start').value, goal: $('goal').value,
    via: $('via').value, inspect: $('inspect').value });
  if ($('inflate').checked) model.markMapParametersChanged(!!state.navView);
  else model.markVehicleParametersChanged(height, headroom);
  pathPointsChanged();
}
$('veh').addEventListener('input', vehicleParametersChanged);

// ---- 内嵌 VTK 离屏帧 ----
function hasVtkSession() {
  return !!(state.navView || state.nativeView);
}

function updateNativeStageControls() { view.updateNativeStageControls(); }

function canVtk() {
  return !!(bridge && typeof bridge.vtkCommand === 'function');
}

function stageName() { return view.stageName(); }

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
  return `view ${$('stageSel').value} ${regionMask()} ${overlayMask()} ${width} ${height} ${Number($('vtkPointSize').value)}`;
}

function showVtkFrame(frame) { view.showVtkFrame(frame); }

function clearVtk() {
  // 已关闭会话的异步返回不能覆盖新会话的画面或错误状态。
  ++state.vtkRequestEpoch;
  state.vtkNeedView = false;
  state.vtkDirect = null;
  state.vtkDrag = null;
  state.vtkWheel = 0;
  state.vtkPointer = null;
  state.vtkFrameSequence = -1;
  view.clearVtkImage();
}

function scheduleVtk() {
  if (state.running || !hasVtkSession() || !canVtk() || state.vtkScheduled || state.vtkBusy) return;
  if (typeof window.requestAnimationFrame === 'function') {
    state.vtkScheduled = true;
    window.requestAnimationFrame(() => { state.vtkScheduled = false; flushVtk(); });
  } else {
    flushVtk();
  }
}

function flushVtk() {
  state.vtkScheduled = false;
  if (state.running || !hasVtkSession() || !canVtk() || state.vtkBusy) return;
  let command = state.vtkDirect;
  state.vtkDirect = null;
  if (!command && state.vtkNeedView) {
    state.vtkNeedView = false;
    command = viewCommand();
  }
  if (!command && state.vtkWheel) {
    const delta = state.vtkWheel;
    state.vtkWheel = 0;
    command = `wheel ${delta.toFixed(2)}`;
  }
  if (!command && state.vtkDrag) {
    const drag = state.vtkDrag;
    state.vtkDrag = null;
    command = `drag ${drag.mode} ${drag.dx.toFixed(2)} ${drag.dy.toFixed(2)}`;
  }
  if (!command) return;
  state.vtkBusy = true;
  const requestEpoch = state.vtkRequestEpoch;
  Promise.resolve(bridge.vtkCommand(command))
    .then((frame) => { if (requestEpoch === state.vtkRequestEpoch) showVtkFrame(frame); })
    .catch((error) => {
      if (requestEpoch === state.vtkRequestEpoch) {
        const message = error.message || String(error);
        $('stageInfo').textContent = `VTK 视图失败：${message}`;
        log(`内嵌 VTK 视图失败：${message}。如果原生会话已关闭或请求超时，请重新构建代价地图后重试。`);
      }
    })
    .finally(() => {
      state.vtkBusy = false;
      if (state.vtkDirect || state.vtkNeedView || state.vtkWheel || state.vtkDrag) scheduleVtk();
    });
}

function requestVtkView() {
  view.updateVtkControlsSummary();
  if (!hasVtkSession()) {
    if (!state.stages) $('stageInfo').textContent = '未加载';
    return;
  }
  if (!canVtk()) {
    $('stageInfo').textContent = '等待 VTK 离屏视图准备';
    return;
  }
  state.vtkNeedView = true;
  scheduleVtk();
}

function sendVtk(command) {
  if (state.running || !hasVtkSession() || !canVtk()) return;
  state.vtkDirect = command;
  scheduleVtk();
}

function queueVtkDrag(mode, dx, dy) {
  if (state.running || !Number.isFinite(dx) || !Number.isFinite(dy) || (!dx && !dy)) return;
  if (!state.vtkDrag || state.vtkDrag.mode !== mode) state.vtkDrag = { mode, dx: 0, dy: 0 };
  state.vtkDrag.dx = Math.max(-1000, Math.min(1000, state.vtkDrag.dx + dx));
  state.vtkDrag.dy = Math.max(-1000, Math.min(1000, state.vtkDrag.dy + dy));
  scheduleVtk();
}

function queueVtkWheel(delta) {
  if (state.running || !Number.isFinite(delta) || !delta) return;
  state.vtkWheel = Math.max(-1000, Math.min(1000, state.vtkWheel + delta));
  scheduleVtk();
}

if (bridge && typeof bridge.onVtkFrame === 'function') {
  bridge.onVtkFrame(showVtkFrame);
}

$('stageSel').onchange = drawDebug;
$('vtkPointSize').oninput = () => { view.updateVtkPointSize(); requestVtkView(); };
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
  state.vtkPointer = { id: event.pointerId, mode, x: event.clientX, y: event.clientY };
  if (typeof cvDbg.setPointerCapture === 'function') cvDbg.setPointerCapture(event.pointerId);
});
cvDbg.addEventListener('pointermove', (event) => {
  if (!state.vtkPointer || event.pointerId !== state.vtkPointer.id) return;
  const dx = event.clientX - state.vtkPointer.x;
  const dy = event.clientY - state.vtkPointer.y;
  state.vtkPointer.x = event.clientX;
  state.vtkPointer.y = event.clientY;
  queueVtkDrag(state.vtkPointer.mode, dx, dy);
});
function endVtkPointer(event) {
  if (!state.vtkPointer || event.pointerId !== state.vtkPointer.id) return;
  if (typeof cvDbg.releasePointerCapture === 'function') cvDbg.releasePointerCapture(event.pointerId);
  state.vtkPointer = null;
}
cvDbg.addEventListener('pointerup', endVtkPointer);
cvDbg.addEventListener('pointercancel', endVtkPointer);
cvDbg.addEventListener('contextmenu', (event) => event.preventDefault());
cvDbg.addEventListener('wheel', (event) => {
  if (!hasVtkSession() || !canVtk()) return;
  event.preventDefault();
  queueVtkWheel(event.deltaY);
}, { passive: false });

// 画布尺寸观察与窗口尺寸监听由View管理。

// ---- 运行 ----
async function run(useAuto = false, costmapOnly = false) {
  if (state.running) return;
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
  if (state.nativeView) {
    // 原生输出没有车辆代价层，回到定制流程前必须清空它，不能复用或覆盖路径会话。
    state.nativeView = null;
    state.stages = null;
    updateNativeStageControls();
    updateNativeLayerControls();
    clearVtk();
  }
  const controls = [...document.querySelectorAll('button,input,select,textarea')]
    .map((element) => [element, element.disabled]);
  const runId = ++runSequence;
    activePlanningElapsedMs = null;
  const clock = () => typeof window.performance?.now === 'function' ? window.performance.now() : Date.now();
  const clickedAt = clock();
  let timingResult = null, navDrawMs = null;
  const mayReuseMap = !costmapOnly && !!state.navView && !state.mapNeedsRebuild;
  let replacementReady = false;
  view.clearPipelineProgress(costmapOnly ? '正在构建代价地图' : '正在运行规划');
  clearTimeout(checkTimer);
  model.setWaypoints({ start: $('start').value, goal: $('goal').value,
    via: $('via').value, inspect: $('inspect').value });
  model.beginTask();
  if (!mayReuseMap) clearVtk();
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
    const r = await bridge.runPipeline(options);
    timingResult = r;
    if (!r.payload && !r.planResult) reportPipelineFailure(r, '未生成结果');
    if (!r.ok) $('logPanel').open = true;
    const isLightPlan = r.reusedMap === true && r.planResult && state.navView;
    if (isLightPlan) {
      model.setPlanResult(r.planResult, options.inspect);
    } else if (r.payload) {
      model.setCostmapResult(r.payload, r.stages, options.inspect);
      replacementReady = true;
      updateNativeStageControls();
      updateNativeLayerControls();
      updateBackendResult(state.navView.meta);
      state.T = computeTransform();
    }
    if (isLightPlan || r.payload) {
      // 原生 CLI 在导出前验证路径点；复用规划只更新预检和路线，不替换整张地图。
      if (state.navView.result?.checks?.length) {
        const roles = useAuto ? ['自动起点', ...options.via.map((_, i) => `中间点 ${i + 1}`), '自动终点'] : waypointRoles(options);
        showWaypointChecks(state.navView.result.checks, roles);
      } else drawNav();
      navDrawMs = lastNavDrawMs;
      // 复用规划只更新二维路径；原生侧会自行推送对应 VTK 路线帧，避免重建整幅三维场景。
      if (!isLightPlan) drawDebug();
      const m = state.navView.meta;
      if (!useAuto && !costmapOnly) {
        const requested = [
          ['起点', $('start').value],
          ...$('via').value.split(/\n/).map((text) => text.trim()).filter(Boolean)
            .map((text, index) => [`中间点 ${index + 1}`, text]),
          ['终点', $('goal').value],
        ];
        (state.navView.result?.waypoints || []).forEach((point, index) => {
          if (!requested[index]) return;
          const [label, text] = requested[index];
          const [x, y] = text.split(',').map(Number);
          const offset = Math.hypot(point.x - x, point.y - y);
          if (Number.isFinite(offset) && offset > 0.001) {
            log(`${label}吸附：请求 (${x.toFixed(6)}, ${y.toFixed(6)}) → 预检候选 (${point.x.toFixed(6)}, ${point.y.toFixed(6)})，偏移 ${offset.toFixed(3)} m`);
          }
        });
      }
      const preferenceStatus = lowObstaclePlanStatus(state.navView.result);
      if (preferenceStatus) log(`低障通行状态：${preferenceStatus}`);
      $('statusNav').textContent =
        `${r.ok ? '成功' : '失败'}：${state.navView.result.message} | ${r.reusedMap ? '复用已建地图' : '地图已构建'} ${m.rows}×${m.cols}@${m.resolution}m | 路径 ${m.path_count} 点 / ${m.path_length.toFixed(1)} m${preferenceStatus ? ` | ${preferenceStatus}` : ''}`;
      const failed = state.navView.result.failed_waypoint;
      if (Number.isInteger(failed) && failed >= 0) {
        const label = state.checkRoles[failed] || `路径点 ${failed + 1}`;
        log(`失败点：${label}；${state.navView.result.message}`);
      }
      const segment = state.navView.result.failed_segment;
      if (Number.isInteger(segment) && segment >= 0) {
        const section = `${state.checkRoles[segment] || `路径点 ${segment + 1}`} → ${state.checkRoles[segment + 1] || `路径点 ${segment + 2}`}`;
        log(`失败路段：${section}；点位可放置不代表路段可达。`);
        state.precheckMessage = `${section}规划失败；点位可放置不代表路段可达。`;
      } else if (!costmapOnly && r.ok) {
        state.precheckMessage = preferenceStatus || '路径规划成功；修改点位后会清除旧路线并重新检查。';
      }
      log(`结果保存在 ${r.exportDir}`);
      view.setPipelineStatus(costmapOnly ? '代价地图构建完成' : `规划完成：${state.navView.result.message}`, r.ok ? 'done' : 'error');
    } else {
      $('statusNav').textContent = `失败：${r.message || r.log || '未生成结果'}${state.navView ? '；保留地图，可调整路径点后重试' : ''}`;
      view.setPipelineStatus(`任务失败：${r.message || r.log || '未生成结果'}`, 'error');
    }
  } catch (error) {
    log(`运行失败：${error.message}`);
    $('statusNav').textContent = `失败：${error.message}${state.navView ? '；保留地图，可调整路径点后重试' : ''}`;
    $('logPanel').open = true;
    view.setPipelineStatus(`任务失败：${error.message}`, 'error');
  } finally {
    flushPipelineLog();
    model.endTask();
    if (!mayReuseMap) {
      if (replacementReady) requestVtkView();
      else state.vtkNeedView = false;
    }
    scheduleVtk();
    actionButton.textContent = actionLabel;
    controls.forEach(([element, disabled]) => { element.disabled = disabled; });
    updateNativeOutputAvailability();
    if (costmapOnly && state.navView && !state.mapNeedsRebuild) scheduleWaypointCheck();
    updatePlanHint();
    view.updateMapFreshness();
    const planningMs = costmapOnly ? null
      : Number.isFinite(state.navView?.result?.elapsed_ms) ? state.navView.result.elapsed_ms
        : Number.isFinite(activePlanningElapsedMs) ? activePlanningElapsedMs : null;
    const statusBeforeTiming = $('statusNav').textContent;
    const showTimingSummary = () => {
      if (runId !== runSequence) return;
      const totalWaitMs = Math.max(0, clock() - clickedAt);
      const timing = [`总等待 ${totalWaitMs.toFixed(0)} ms`];
      if (planningMs !== null) timing.unshift(`规划算法 ${planningMs.toFixed(0)} ms`);
      const nativeMs = timingResult?.timings?.nativeTotalMs;
      const exportReadMs = timingResult?.timings?.readExportMs;
      if (Number.isFinite(nativeMs)) timing.push(`原生总耗时 ${Math.max(0, nativeMs).toFixed(0)} ms`);
      if (Number.isFinite(exportReadMs)) timing.push(`导出读取 ${Math.max(0, exportReadMs).toFixed(0)} ms`);
      if (navDrawMs !== null) timing.push(`本次二维绘制 ${navDrawMs.toFixed(1)} ms`);
      $('statusNav').textContent = `${statusBeforeTiming} | ${timing.join(' · ')}`;
    };
    if (typeof window.requestAnimationFrame === 'function') window.requestAnimationFrame(showTimingSummary);
    else setTimeout(showTimingSummary, 0);
  }
}

async function runNativeOutput() {
  if (state.running) return;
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
  model.prepareNativeOutput();
  for (const id of ['start', 'goal', 'via', 'inspect']) $(id).value = '';
  updateBackendResult(null);
  updateNativeStageControls();
  clearVtk();
  state.running = true;
  drawNav();
  controls.forEach(([element]) => { element.disabled = true; });
  const button = $('btnNativeOutput');
  const label = button.textContent;
  button.textContent = '原生输出中…';
  $('statusNav').textContent = '正在运行原生算法官方默认参数；不会构建车辆代价地图、预检或路径规划…';
  log(`正在运行 ${groundBackends[backend]} 原生算法输出；完整 PCD、官方默认参数，不使用项目参数、ROI 或路径点。`);
  try {
    const result = await bridge.runPipeline({
      pcd,
      embeddedView: true,
      nativeOutput: true,
      groundBackend: backend,
    });
    if (!result.ok || !result.nativeOutput || !result.nativeMeta || !Array.isArray(result.nativeStages)) {
      const error = new Error(result.message || result.log || '未生成有效原生算法输出');
      error.pipelineResult = result;
      throw error;
    }
    model.setNativeResult(result.nativeMeta, result.nativeStages);
    updateNativeStageControls();
    updateNativeLayerControls();
    $('stageSel').value = backend === 'grid_map' ? 'terrain' : 'segmentation';
    updateNativeResult(state.nativeView.meta);
    $('statusNav').textContent = `原生算法输出完成：${state.nativeView.meta.backend_label}；固定官方默认参数，非车辆代价地图，不支持预检或路径规划`;
    log(`原生结果保存在 ${result.exportDir}`);
    activatePanel('dbg');
    requestVtkView();
  } catch (error) {
    $('logPanel').open = true;
    $('statusNav').textContent = `原生算法输出失败：${error.message || error}`;
    if (error.pipelineResult) reportPipelineFailure(error.pipelineResult, '原生算法输出失败');
    else log(`原生算法输出失败：${error.message || error}`);
  } finally {
    flushPipelineLog();
    model.endTask();
    scheduleVtk();
    button.textContent = label;
    controls.forEach(([element, disabled]) => { element.disabled = disabled; });
    updateNativeOutputAvailability();
    updatePlanHint();
  }
}

$('btnPick').onclick = async () => {
  const p = await bridge.pickPcd();
  if (!p) return;
  $('pcd').value = p;
  $('pcd').title = p;
  $('mapName').textContent = '当前地图：' + p.split(/[\\/]/).pop();
  updateBackendResult(null);
  model.resetForPcd(p);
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
    const p = await bridge.saveMap();
    log(p ? `已保存：${p}` : '请先生成地图，或已取消保存');
  } catch (error) { log(`保存失败：${error.message}`); }
};
bridge.onLog((text) => {
  handlePipelineLog(text);
});
$('logPanel').addEventListener('toggle', () => {
  if ($('logPanel').open) $('log').scrollTop = $('log').scrollHeight;
});

// 默认值来自共享配置及常规导航控件；路径点、地图路径和ROI不持久化。
updateGroundBackendControls();
const settingsDefaults = collectSettings();
for (const id of settingValueIds) $(id).addEventListener(
  id === 'planner' || id === 'stageSel' || id === 'groundBackend' ? 'change' : 'input', scheduleSettingsSave);
for (const id of settingCheckIds) $(id).addEventListener('change', scheduleSettingsSave);
for (const id of settingDetailIds) $(id).addEventListener('toggle', scheduleSettingsSave);
document.querySelectorAll('[data-region],[data-overlay]').forEach(input => input.addEventListener('change', scheduleSettingsSave));
$('btnDefaults').onclick = () => {
  if (state.running || !state.settingsReady) return;
  const previous = collectSettings();
    state.settingsReady = false;
  applySettings(settingsDefaults);
  state.settingsReady = true;
  const inflationGeometryChanged = (previous.checks.inflate || settingsDefaults.checks.inflate) &&
    previous.values.margin !== settingsDefaults.values.margin;
  if (mapParameterIds.some(id => previous.values[id] !== settingsDefaults.values[id]) ||
      mapCheckIds.some(id => previous.checks[id] !== settingsDefaults.checks[id]) || inflationGeometryChanged) mapParametersChanged();
  else if (previous.values.veh !== settingsDefaults.values.veh) vehicleParametersChanged();
  else if (['radius', 'margin', 'planner', ...pipeline.fields.filter(field => field.affectsRoute).map(field => field.id)]
      .some(id => previous.values[id] !== settingsDefaults.values[id]) ||
           ['reverse', 'smooth'].some(id => previous.checks[id] !== settingsDefaults.checks[id])) pathPointsChanged();
  else { drawNav(); requestVtkView(); }
  return saveSettingsSnapshot(collectSettings());
};
if (typeof bridge.onSettingsFlush === 'function') {
  bridge.onSettingsFlush(async () => {
    await settingsInitialized;
    if (!state.settingsReady) return;
    // 关闭时现场读取，包含仍在焦点中、尚未触发 change 的最后一次输入。
    return saveSettingsSnapshot(collectSettings(), true);
  });
}

    function start() {
      view.setHandlers({ requestVtkView, scheduleSettingsSave });
      view.start();
      if (!settingsInitialized) settingsInitialized = initializeSettings();
      return settingsInitialized;
    }
    return {
      start, getState: () => Object.freeze({ ...state }),
      run, runNativeOutput, scheduleWaypointCheck, showWaypointChecks,
      requestVtkView, pathPointsChanged, inspectChanged,
    };
  };
  if (typeof module === 'object' && module.exports) module.exports = { createController: api.createController };
})();
