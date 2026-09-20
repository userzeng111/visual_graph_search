const $ = (id) => document.getElementById(id);
const cvNav = $('cvNav');
const ctxNav = cvNav.getContext('2d');
const cvDbg = $('cvDbg');

let navView = null;
let stages = null;
let T = null;
let running = false;
let vtkBusy = false;
let vtkScheduled = false;
let vtkNeedView = false;
let vtkDirect = null;
let vtkDrag = null;
let vtkWheel = 0;
let vtkFrameSequence = -1;
let vtkPointer = null;

function log(s) {
  $('log').textContent += s + '\n';
  $('log').scrollTop = $('log').scrollHeight;
}

function activatePanel(name) {
  document.querySelectorAll('.tab').forEach((tab) => tab.classList.remove('active'));
  document.querySelectorAll('.panel').forEach((panel) => panel.classList.remove('active'));
  const tab = document.querySelector(`.tab[data-panel="${name}"]`);
  const panel = $(`panel-${name}`);
  if (tab) tab.classList.add('active');
  if (panel) panel.classList.add('active');
  resizeAll();
  if (name === 'dbg') requestVtkView();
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
  return found ? mask : 27;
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
  const pad = 24;
  const scale = Math.min(
    (cvNav.width - 2 * pad) / Math.max(w_m, 1e-6),
    (cvNav.height - 2 * pad) / Math.max(h_m, 1e-6)
  );
  const ox = pad + (cvNav.width - 2 * pad - w_m * scale) / 2;
  const oy = pad + (cvNav.height - 2 * pad - h_m * scale) / 2;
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
  const px = cssX * devicePixelRatio;
  const py = cssY * devicePixelRatio;
  return [
    t.origin_x + (px - t.ox) / t.scale,
    t.origin_y + (t.h_m - (py - t.oy) / t.scale),
  ];
}

function drawNav() {
  ctxNav.setTransform(1, 0, 0, 1, 0, 0);
  ctxNav.fillStyle = '#0d1014';
  ctxNav.fillRect(0, 0, cvNav.width, cvNav.height);
  if (!navView) return;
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
}

cvNav.addEventListener('click', (ev) => {
  if (!navView || running) { log('请先完成代价地图生成'); return; }
  const rect = cvNav.getBoundingClientRect();
  const [x, y] = cssToWorldNav(ev.clientX - rect.left, ev.clientY - rect.top);
  const m = navView.meta;
  const c = Math.floor((x - m.origin_x) / m.resolution);
  const r = Math.floor((y - m.origin_y) / m.resolution);
  if (c < 0 || r < 0 || c >= m.cols || r >= m.rows) { log('点选位置在地图之外'); return; }
  const text = `${x.toFixed(2)},${y.toFixed(2)}`;
  const mode = $('pickMode').value;
  if (mode === 'via') $('via').value = [$('via').value.trim(), text].filter(Boolean).join('\n');
  else $(mode).value = text;
  if (mode === 'start') $('pickMode').value = 'goal';
  const g = m.ground_z[r * m.cols + c];
  const hasGround = Number.isFinite(g);
  log(`选中 ${text} | 地面 ${hasGround ? g.toFixed(3) + ' m' : '未知'} | 固定车高 ${m.vehicle_height} m | 车顶 ${hasGround ? (g + m.vehicle_height).toFixed(3) + ' m' : '未知'}`);
  const ceiling = m.ceiling_z[r * m.cols + c];
  const reference = m.reference_ground_z?.[r * m.cols + c];
  log(`实体占据：${navView.occupied?.[r * m.cols + c] ? '已观测' : '无'} | 障碍分类参考地面：${Number.isFinite(reference) ? reference.toFixed(3) + ' m' : '待定'} | 规划阻挡：${navView.lethal?.[r * m.cols + c] ? '是' : '否'}`);
  log(`已分类最近非地面点：${Number.isFinite(ceiling) ? ceiling.toFixed(3) + ' m' : '未确定'} | 代价 ${m.cost[r * m.cols + c]}`);
  const layers = navView.layerMask?.[r * m.cols + c];
  if (layers !== undefined) {
    const names = ['空闲', '致命', '低障', '高空实体', '膨胀', '未确定空间', '地形超限', '已占据·高度待定'];
    log(`该格同时存在：${names.filter((_, i) => layers & (1 << i)).join('、') || '无已分类层'}`);
    if (navView.unclassified?.[r * m.cols + c]) log('该格观测到未定高度实体，保持不可通行');
  }
});

// ---- 内嵌 VTK 离屏帧 ----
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
  if (!navView || !frame || typeof frame.image !== 'string') return;
  const sequence = Number(frame.sequence);
  if (Number.isFinite(sequence) && sequence < vtkFrameSequence) return;
  if (Number.isFinite(sequence)) vtkFrameSequence = sequence;
  cvDbg.src = frame.image;
  $('stageInfo').textContent = `${stageName()}：已显示 VTK 帧${Number.isFinite(sequence) ? ` #${sequence}` : ''}`;
}

function clearVtk() {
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
  if (!navView || !canVtk() || vtkScheduled || vtkBusy) return;
  if (typeof window.requestAnimationFrame === 'function') {
    vtkScheduled = true;
    window.requestAnimationFrame(() => { vtkScheduled = false; flushVtk(); });
  } else {
    flushVtk();
  }
}

function flushVtk() {
  vtkScheduled = false;
  if (!navView || !canVtk() || vtkBusy) return;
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
  Promise.resolve(window.pcdnav.vtkCommand(command))
    .then(showVtkFrame)
    .catch((error) => { $('stageInfo').textContent = `VTK 视图失败：${error.message || error}`; })
    .finally(() => {
      vtkBusy = false;
      if (vtkDirect || vtkNeedView || vtkWheel || vtkDrag) scheduleVtk();
    });
}

function requestVtkView() {
  if (!navView) {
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
  if (!navView || !canVtk()) return;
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
if ($('vtkTop')) $('vtkTop').onclick = () => { $('stageSel').value = 'top'; requestVtkView(); };
if ($('vtkReset')) $('vtkReset').onclick = () => sendVtk('reset');

cvDbg.addEventListener('pointerdown', (event) => {
  if (!navView || !canVtk()) return;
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
  if (!navView || !canVtk()) return;
  event.preventDefault();
  queueVtkWheel(event.deltaY);
}, { passive: false });

if (typeof ResizeObserver === 'function') {
  new ResizeObserver(() => requestVtkView()).observe(cvDbg);
}

// ---- 运行 ----
async function run(useAuto = false, costmapOnly = false) {
  if (running) return;
  const pcd = $('pcd').value;
  if (!pcd) { log('请先选择 PCD'); return; }
  running = true;
  navView = null;
  stages = null;
  T = null;
  clearVtk();
  drawNav();
  document.querySelectorAll('button').forEach((button) => { button.disabled = true; });
  $('statusNav').textContent = '运行中…';
  log(costmapOnly ? '构建离线代价地图…' : '运行离线流程…');
  try {
    const r = await window.pcdnav.runPipeline({
      pcd,
      embeddedView: true,
      roi: $('roi').value.trim() || undefined,
      costmapOnly,
      autoGoals: useAuto,
      resolution: $('res').value,
      voxel: $('voxel').value,
      vehicle: $('veh').value,
      groundVoxel: $('groundVoxel').value,
      groundInlier: $('groundInlier').value,
      groundClassify: $('groundClassify').value,
      noiseRadius: $('noiseRadius').value,
      noiseNeighbors: $('noiseNeighbors').value,
      supportRadius: $('supportRadius').value,
      obstacleGroundRadius: $('obstacleGroundRadius').value,
      maxStep: $('maxStep').value,
      radius: $('radius').value,
      margin: $('margin').value,
      planner: $('planner').value,
      allowReverse: $('reverse').checked,
      noSmooth: !$('smooth').checked,
      via: $('via').value.split(/\n/).map((value) => value.trim()).filter(Boolean),
      inspect: $('inspect').value.trim() || undefined,
      start: useAuto ? undefined : ($('start').value || undefined),
      goal: useAuto ? undefined : ($('goal').value || undefined),
    });
    if (!r.payload) log(r.log || '未生成结果');
    if (r.payload) {
      navView = r.payload;
      stages = r.stages;
      T = computeTransform();
      drawNav();
      drawDebug();
      const m = navView.meta;
      $('statusNav').textContent =
        `${r.ok ? '成功' : '失败'}：${navView.result.message} | 代价图 ${m.rows}×${m.cols}@${m.resolution}m | 路径 ${m.path_count} 点 / ${m.path_length.toFixed(1)} m`;
      log(`结果保存在 ${r.exportDir}`);
    } else {
      $('statusNav').textContent = '失败';
    }
  } catch (error) {
    log(`运行失败：${error.message}`);
    $('statusNav').textContent = '失败';
  } finally {
    running = false;
    document.querySelectorAll('button').forEach((button) => { button.disabled = false; });
  }
}

$('btnPick').onclick = async () => {
  const p = await window.pcdnav.pickPcd();
  if (!p) return;
  $('pcd').value = p;
  $('pcd').title = p;
  $('mapName').textContent = '当前地图：' + p.split(/[\\/]/).pop();
  navView = null;
  stages = null;
  T = null;
  clearVtk();
  for (const id of ['start', 'goal', 'via', 'inspect', 'roi']) $(id).value = '';
  drawNav();
  $('statusNav').textContent = '已选择地图，请生成代价地图';
  log('地图: ' + p);
};
$('btnRun').onclick = () => run(false);
$('btnBuild').onclick = () => run(false, true);
$('btnAuto').onclick = () => { $('start').value = ''; $('goal').value = ''; run(true); };
$('btnVtk').onclick = async () => {
  if (!navView) await run(false, true);
  if (navView) activatePanel('dbg');
};
$('btnViaUndo').onclick = () => { const lines = $('via').value.trim().split(/\n/); lines.pop(); $('via').value = lines.join('\n'); };
$('btnViaClear').onclick = () => { $('via').value = ''; };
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

resizeAll();
