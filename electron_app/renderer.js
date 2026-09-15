const $ = (id) => document.getElementById(id);
const cvNav = $('cvNav');
const ctxNav = cvNav.getContext('2d');
const cvDbg = $('cvDbg');
const ctxDbg = cvDbg.getContext('2d');

let navView = null; // costmap payload
let stages = null;  // debug xyz stages
let T = null;
let pending = 'start';
let hover = null;
let activePanel = 'nav';

function log(s) {
  $('log').textContent += s + '\n';
  $('log').scrollTop = $('log').scrollHeight;
}

// ---- Tab 切换：代价地图 / 调试 ----
document.querySelectorAll('.tab').forEach((el) => {
  el.onclick = () => {
    document.querySelectorAll('.tab').forEach((t) => t.classList.remove('active'));
    document.querySelectorAll('.panel').forEach((p) => p.classList.remove('active'));
    el.classList.add('active');
    activePanel = el.dataset.panel;
    $(`panel-${activePanel}`).classList.add('active');
    if (activePanel === 'nav') drawNav();
    else drawDebug();
  };
});

function fitCanvas(cv) {
  const rect = cv.getBoundingClientRect();
  cv.width = Math.max(1, Math.floor(rect.width * devicePixelRatio));
  cv.height = Math.max(1, Math.floor(rect.height * devicePixelRatio));
}

function resizeAll() {
  fitCanvas(cvNav);
  fitCanvas(cvDbg);
  T = computeTransform();
  drawNav();
  drawDebug();
}
window.addEventListener('resize', resizeAll);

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

function regionColor(v) {
  switch (v) {
    case 0: return [210, 218, 228];
    case 1: return [255, 193, 94];
    case 2: return [30, 34, 42];
    case 3: return [170, 140, 200];
    case 4: return [90, 100, 120];
    default: return [40, 48, 62];
  }
}

function drawNav() {
  ctxNav.setTransform(1, 0, 0, 1, 0, 0);
  ctxNav.fillStyle = '#0d1014';
  ctxNav.fillRect(0, 0, cvNav.width, cvNav.height);
  if (!navView) return;
  T = computeTransform();
  const { rows, cols, region, path } = navView;
  const img = ctxNav.createImageData(cols, rows);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const [R, G, B] = regionColor(region[r * cols + c] || 0);
      const ir = rows - 1 - r;
      const i = (ir * cols + c) * 4;
      img.data[i] = R; img.data[i + 1] = G; img.data[i + 2] = B; img.data[i + 3] = 255;
    }
  }
  const off = document.createElement('canvas');
  off.width = cols; off.height = rows;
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

cvNav.addEventListener('click', async (ev) => {
  if (!navView) { log('请先运行全流程'); return; }
  const rect = cvNav.getBoundingClientRect();
  const [x, y] = cssToWorldNav(ev.clientX - rect.left, ev.clientY - rect.top);
  const text = `${x.toFixed(2)},${y.toFixed(2)}`;
  if (pending === 'start') {
    $('start').value = text; pending = 'goal';
    log(`起点 ${text} — 再点设终点`);
  } else {
    $('goal').value = text; pending = 'start';
    log(`终点 ${text} — 规划中…`);
    await run(false);
  }
});

// ---- 调试页：阶段点云俯视 ----
function currentStage() {
  if (!stages) return null;
  return stages[$('stageSel').value] || null;
}

function drawDebug() {
  ctxDbg.setTransform(1, 0, 0, 1, 0, 0);
  ctxDbg.fillStyle = '#0d1014';
  ctxDbg.fillRect(0, 0, cvDbg.width, cvDbg.height);
  const s = currentStage();
  const name = $('stageSel').selectedOptions[0].text;
  if (!s || !s.xs.length) {
    $('stageInfo').textContent = name + '：无数据（请先运行全流程）';
    return;
  }
  const n = s.xs.length;
  let minx = s.xs[0], maxx = minx, miny = s.ys[0], maxy = miny;
  let minz = s.zs[0], maxz = minz;
  for (let i = 0; i < n; i++) {
    if (s.xs[i] < minx) minx = s.xs[i];
    if (s.xs[i] > maxx) maxx = s.xs[i];
    if (s.ys[i] < miny) miny = s.ys[i];
    if (s.ys[i] > maxy) maxy = s.ys[i];
    if (s.zs[i] < minz) minz = s.zs[i];
    if (s.zs[i] > maxz) maxz = s.zs[i];
  }
  const pad = 30;
  const w = maxx - minx || 1, h = maxy - miny || 1;
  const scale = Math.min((cvDbg.width - 2 * pad) / w, (cvDbg.height - 2 * pad) / h);
  const ox = pad + (cvDbg.width - 2 * pad - w * scale) / 2;
  const oy = pad + (cvDbg.height - 2 * pad - h * scale) / 2;
  const span = Math.max(1e-6, maxz - minz);
  for (let i = 0; i < n; i++) {
    const t = (s.zs[i] - minz) / span;
    const px = ox + (s.xs[i] - minx) * scale;
    const py = oy + (h - (s.ys[i] - miny)) * scale; // 北在上
    const R = Math.floor(255 * Math.min(1, Math.max(0, 1.5 * t - 0.2)));
    const G = Math.floor(255 * Math.min(1, Math.max(0, 1 - Math.abs(t - 0.5) * 2)));
    const B = Math.floor(255 * Math.min(1, Math.max(0, 1.2 - 1.5 * t)));
    ctxDbg.fillStyle = `rgb(${R},${G},${B})`;
    ctxDbg.fillRect(px, py, 2, 2);
  }
  $('stageInfo').textContent =
    `${name} | N=${n} | Z=[${minz.toFixed(2)}, ${maxz.toFixed(2)}] | 俯视着色=高度`;
}

$('stageSel').onchange = drawDebug;

// ---- 运行 ----
async function run(useAuto) {
  const pcd = $('pcd').value;
  if (!pcd) { log('请先选择 PCD'); return; }
  $('statusNav').textContent = '运行中…';
  log('运行全流程（代价地图 + 寻路 + 调试阶段导出）…');
  const r = await window.pcdnav.runPipeline({
    pcd,
    debugVtk: false, // 默认不弹窗；调试页内嵌
    resolution: $('res').value,
    voxel: $('voxel').value,
    vehicle: $('veh').value,
    start: useAuto ? undefined : ($('start').value || undefined),
    goal: useAuto ? undefined : ($('goal').value || undefined),
  });
  log(r.log || '');
  if (r.payload) {
    navView = r.payload;
    stages = r.stages;
    T = computeTransform();
    drawNav();
    drawDebug();
    const m = navView.meta;
    $('statusNav').textContent =
      `代价图 ${m.rows}×${m.cols}@${m.resolution}m | 路径 ${m.path_count} 点 / ${m.path_length.toFixed(1)} m`;
    log('可在顶部标签切换「代价地图导航 / 调试可视化」。');
  } else {
    $('statusNav').textContent = '失败';
  }
}

$('btnPick').onclick = async () => {
  const p = await window.pcdnav.pickPcd();
  if (p) { $('pcd').value = p; log('地图: ' + p); }
};
$('btnRun').onclick = () => run(false);
$('btnAuto').onclick = () => { $('start').value = ''; $('goal').value = ''; run(true); };
$('btnVtk').onclick = () => {
  log('请用命令行单独跑 --debug-vtk，或勾选后重跑（会阻塞等关窗）。应用内请用「调试可视化」页。');
};

resizeAll();
