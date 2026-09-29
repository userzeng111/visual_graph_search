'use strict';

// 真实 Electron 回归：node electron_app/check_backends_ui.js。
// 运行前先完成三后端原生构建；本脚本不会使用或改写用户的正式配置目录。
const childProcess = require('child_process');
const fs = require('fs');
const net = require('net');
const os = require('os');
const path = require('path');

const root = path.resolve(__dirname, '..');
const output = process.env.PCDNAV_UI_OUTPUT
  ? path.resolve(process.env.PCDNAV_UI_OUTPUT)
  : path.join(root, 'native_nav', 'validation', 'backends_20260921', 'ui');
const defaultElectron = 'D:\\DevTools\\electron\\node_modules\\electron\\dist\\electron.exe';
const defaultPlaywright = 'C:\\Users\\曾云飞\\AppData\\Local\\npm-cache\\_npx\\31e32ef8478fbf80\\node_modules\\playwright';
const defaultMap = path.join(root, 'PCD', 'maps', 'lio_park_GlobalMap.pcd');
const backends = [
  { id: 'local', label: '自实现局部平面', values: {} },
  { id: 'grid_map', label: 'grid_map 高程', values: {} },
  { id: 'csf', label: 'CSF 地面分离', values: {} },
];

function requirePlaywright() {
  const candidates = [process.env.PCDNAV_PLAYWRIGHT, defaultPlaywright, 'playwright'].filter(Boolean);
  for (const candidate of candidates) {
    try { return require(candidate); } catch (_) { /* 继续检查下一个位置。 */ }
  }
  throw new Error('未找到 Playwright，请设置 PCDNAV_PLAYWRIGHT 为模块目录');
}

function electronPath() {
  const candidates = [process.env.PCDNAV_ELECTRON, defaultElectron,
    path.join(__dirname, 'node_modules', 'electron', 'dist', 'electron.exe')].filter(Boolean);
  const executable = candidates.find(candidate => fs.existsSync(candidate));
  if (!executable) throw new Error('未找到 Electron，请设置 PCDNAV_ELECTRON 为 electron.exe 绝对路径');
  return executable;
}

function freePort() {
  return new Promise((resolve, reject) => {
    const server = net.createServer();
    server.once('error', reject);
    server.listen(0, '127.0.0.1', () => {
      const address = server.address();
      server.close(error => error ? reject(error) : resolve(address.port));
    });
  });
}

function wait(milliseconds) {
  return new Promise(resolve => setTimeout(resolve, milliseconds));
}

async function connect(playwright, port, child, outputTail) {
  for (let attempt = 0; attempt < 180; ++attempt) {
    if (child.exitCode !== null) throw new Error(`Electron 提前退出：${child.exitCode}\n${outputTail()}`);
    try { return await playwright.chromium.connectOverCDP(`http://127.0.0.1:${port}`); }
    catch (_) { await wait(500); }
  }
  throw new Error(`无法连接 Electron 调试端口\n${outputTail()}`);
}

async function pageFor(browser) {
  for (let attempt = 0; attempt < 120; ++attempt) {
    const page = browser.contexts().flatMap(context => context.pages())
      .find(candidate => candidate.url().startsWith('file:'));
    if (page) {
      await page.waitForLoadState('domcontentloaded');
      await page.waitForFunction(() => window.pcdnavMVC?.controller?.getState()?.settingsReady === true,
        null, { timeout: 30000 });
      return page;
    }
    await wait(250);
  }
  throw new Error('未找到主窗口页面');
}

function validWaypoints(file) {
  try {
    const data = JSON.parse(fs.readFileSync(file, 'utf8'));
    const points = Array.isArray(data.waypoints) && data.waypoints.length >= 2 ? data.waypoints : data.points;
    if (!Array.isArray(points) || points.length < 2 || !points.every(point =>
      Number.isFinite(point?.x) && Number.isFinite(point?.y))) return null;
    return { file, start: points[0], goal: points[points.length - 1] };
  } catch (_) { return null; }
}

function routeFor(backend) {
  const upper = backend.toUpperCase();
  const candidates = [process.env[`PCDNAV_UI_${upper}_PATH_JSON`], process.env.PCDNAV_UI_PATH_JSON,
    path.join(root, 'native_nav', 'validation', 'backends_20260921', `park_${backend}`, 'path.json'),
    path.join(root, 'native_nav', 'validation', 'backends_20260921', `park_backend_${backend}`, 'path.json'),
    path.join(root, 'native_nav', 'validation', 'backends_20260921', 'park_backend', 'path.json'),
    path.join(root, 'native_nav', 'validation', 'accepted_20260920', 'navigation', 'park_auto_path.json')].filter(Boolean);
  const route = candidates.map(validWaypoints).find(Boolean);
  if (!route) throw new Error(`未找到 ${backend} 的有效路径点 JSON；可设置 PCDNAV_UI_${upper}_PATH_JSON`);
  return route;
}

function writeSummary(summary, file = 'ui_check.json') {
  fs.mkdirSync(output, { recursive: true });
  fs.writeFileSync(path.join(output, file), JSON.stringify(summary, null, 2) + '\n', 'utf8');
}

async function setMap(page, file) {
  if (!fs.existsSync(file)) throw new Error(`PCD 地图不存在：${file}`);
  await page.evaluate((pcd) => {
    document.getElementById('pcd').value = pcd;
    document.getElementById('pcd').title = pcd;
    document.getElementById('mapName').textContent = `当前地图：${pcd.split(/[\\/]/).pop()}`;
  }, file);
}

async function pipelineState(page, screenshotName = '') {
  const state = await page.evaluate(() => {
    const ui = window.pcdnavMVC.controller.getState();
    return {
    running: ui.running,
    hasMap: !!ui.navView,
    backend: ui.navView?.meta?.backend_id || '',
    status: document.getElementById('statusNav').textContent,
    log: document.getElementById('log').textContent.slice(-5000),
    mapNeedsRebuild: ui.mapNeedsRebuild,
  }; });
  if (screenshotName) {
    const screenshot = path.join(output, screenshotName);
    await page.screenshot({ path: screenshot }).catch(() => {});
    state.screenshot = screenshot;
  }
  return state;
}

function pipelineStateText(state) {
  return `状态：${state.status || '无'}；运行中：${state.running}；已加载地图：${state.hasMap}；` +
    `实际后端：${state.backend || '无'}；地图日志：${state.log || '无'}`;
}

async function build(page, backend) {
  await page.locator('#mapSettings').evaluate(element => { element.open = true; });
  await page.locator('#backendSettings').evaluate(element => { element.open = true; });
  await page.locator('#groundBackend').selectOption(backend.id);
  const visible = await page.evaluate(() => [...document.querySelectorAll('[data-ground-backend]')]
    .filter(element => !element.hidden).map(element => element.dataset.groundBackend));
  if (visible.length !== 1 || visible[0] !== backend.id) throw new Error(`${backend.id} 参数区未正确显示`);
  for (const [id, value] of Object.entries(backend.values)) await page.locator(`#${id}`).fill(value);
  if (backend.slope !== undefined) await page.locator('#csfSlopeSmoothing').setChecked(backend.slope);
  const invalidated = await page.evaluate(() => window.pcdnavMVC.controller.getState().mapNeedsRebuild);
  await page.screenshot({ path: path.join(output, `01_${backend.id}_configured.png`) });
  await page.locator('#btnBuild').click();
  try {
    // 先等待本次请求完成；若导出校验失败，不能再以 navView 条件静默等待至超时。
    await page.waitForFunction(() => !window.pcdnavMVC.controller.getState().running, null, { timeout: 240000 });
  } catch (error) {
    const state = await pipelineState(page, `99_${backend.id}_build_timeout.png`);
    throw new Error(`${backend.id} 构建在 240 秒内没有结束：${pipelineStateText(state)}`);
  }
  const settled = await pipelineState(page);
  if (!settled.hasMap || settled.backend !== backend.id) {
    const failure = await pipelineState(page, `99_${backend.id}_build_failure.png`);
    throw new Error(`${backend.id} 构建没有建立匹配的地图：${pipelineStateText(failure)}`);
  }
  const result = await page.evaluate(() => {
    const view = window.pcdnavMVC.controller.getState().navView;
    return { backend: view.meta.backend_id, label: view.meta.backend_label, revision: view.meta.backend_revision,
      status: document.getElementById('statusNav').textContent, result: view.result };
  });
  if (result.backend !== backend.id) throw new Error(`${backend.id} 构建结果后端元数据不匹配`);
  await page.screenshot({ path: path.join(output, `02_${backend.id}_costmap.png`) });
  return { ...result, invalidated };
}

async function clickWaypoint(page, role, point) {
  await page.locator('#pickMode').selectOption(role);
  const target = await page.evaluate(([x, y]) => {
    const ui = window.pcdnavMVC.controller.getState();
    if (!ui.navView || !ui.T) throw new Error('代价地图尚未准备好点选');
    const [px, py] = window.pcdnavMVC.view.worldToPix(x, y);
    const rect = cvNav.getBoundingClientRect();
    return { x: rect.left + px / devicePixelRatio, y: rect.top + py / devicePixelRatio };
  }, [point.x, point.y]);
  await page.mouse.click(target.x, target.y);
}

async function planWithMouse(page, backend) {
  const route = routeFor(backend.id);
  await page.locator('[data-panel="nav"]').click();
  await page.evaluate(() => { document.getElementById('start').value = ''; document.getElementById('goal').value = ''; });
  await clickWaypoint(page, 'start', route.start);
  await clickWaypoint(page, 'goal', route.goal);
  await page.waitForFunction(() => {
    const ui = window.pcdnavMVC.controller.getState();
    return !ui.mapNeedsRebuild && ui.waypointChecks.length >= 2;
  }, null, { timeout: 30000 });
  const checks = await page.evaluate(() => window.pcdnavMVC.controller.getState().waypointChecks
    .map(check => ({ valid: check.valid, requested_valid: check.requested_valid, reason: check.reason })));
  const logBefore = await page.locator('#log').textContent();
  await page.locator('#btnRun').click();
  await page.waitForFunction(before => !window.pcdnavMVC.controller.getState().running && document.getElementById('log').textContent.length > before.length,
    logBefore, { timeout: 120000 });
  const result = await page.evaluate((before) => {
    const result = window.pcdnavMVC.controller.getState().navView?.result;
    return { success: result?.success === true, message: result?.message || '',
    reused: document.getElementById('log').textContent.slice(before.length).includes('未重建地图'),
    status: document.getElementById('statusNav').textContent,
  }; }, logBefore);
  await page.screenshot({ path: path.join(output, `03_${backend.id}_mouse_plan.png`) });
  return { route: route.file, checks, ...result };
}

async function inspectVtk(page, backend) {
  await page.locator('[data-panel="dbg"]').click();
  const state = () => page.evaluate(() => ({ sequence: window.pcdnavMVC.controller.getState().vtkFrameSequence,
    src: document.getElementById('cvDbg').src }));
  const waitFrame = async (before, name) => page.waitForFunction(({ sequence, src }) =>
    window.pcdnavMVC.controller.getState().vtkFrameSequence > sequence && document.getElementById('cvDbg').src !== src, before,
  { timeout: 30000 }).catch(() => { throw new Error(`VTK ${name} 未生成新的图像帧`); });
  const beforeTerrain = await state();
  await page.locator('#stageSel').selectOption('terrain');
  await waitFrame(beforeTerrain, '地面模型');
  const image = page.locator('#cvDbg');
  const box = await image.boundingBox();
  if (!box) throw new Error('无法定位内嵌 VTK 图像');
  const beforeRotate = await state();
  await page.mouse.move(box.x + box.width * .5, box.y + box.height * .5);
  await page.mouse.down();
  await page.mouse.move(box.x + box.width * .6, box.y + box.height * .57, { steps: 4 });
  await page.mouse.up();
  await waitFrame(beforeRotate, '旋转');
  const beforePan = await state();
  await page.keyboard.down('Shift');
  await page.mouse.down();
  await page.mouse.move(box.x + box.width * .53, box.y + box.height * .48, { steps: 3 });
  await page.mouse.up();
  await page.keyboard.up('Shift');
  await waitFrame(beforePan, '平移');
  const beforeZoom = await state();
  await page.mouse.wheel(0, 180);
  await waitFrame(beforeZoom, '缩放');
  const beforeCostmap = await state();
  await page.locator('#stageSel').selectOption('costmap');
  await waitFrame(beforeCostmap, '代价地图');
  const lethal = page.locator('input[data-region="1"]');
  if (!await lethal.isChecked()) {
    const beforeEnable = await state();
    await lethal.setChecked(true);
    await waitFrame(beforeEnable, '致命图层恢复');
  }
  const beforeLayer = await state();
  await lethal.setChecked(false);
  await waitFrame(beforeLayer, '致命图层切换');
  await page.screenshot({ path: path.join(output, `04_${backend.id}_costmap_interactive.png`) });
  return { terrain: true, rotate: true, pan: true, zoom: true, lethalVisible: await lethal.isChecked() };
}

async function closeApplication(page, browser, child) {
  if (child.exitCode !== null) return;
  try { await page.evaluate(() => window.close()); } catch (_) { /* 进程可能已退出。 */ }
  for (let attempt = 0; attempt < 100 && child.exitCode === null; ++attempt) await wait(100);
  await browser.close().catch(() => {});
  if (child.exitCode === null) child.kill();
}

async function disposeFailedLaunch(browser, child) {
  if (browser) {
    try {
      const page = browser.contexts().flatMap(context => context.pages())
        .find(candidate => candidate.url().startsWith('file:'));
      if (page) await page.evaluate(() => window.close());
    } catch (_) { /* 测试窗口可能尚未创建，继续结束本脚本启动的进程。 */ }
    await browser.close().catch(() => {});
  }
  for (let attempt = 0; attempt < 100 && child.exitCode === null; ++attempt) await wait(100);
  if (child.exitCode === null) child.kill();
  for (let attempt = 0; attempt < 100 && child.exitCode === null; ++attempt) await wait(100);
}

async function launch(playwright, wrapper, userData) {
  const port = await freePort();
  let stderr = '', stdout = '';
  const child = childProcess.spawn(electronPath(), [`--remote-debugging-port=${port}`, wrapper], {
    cwd: root,
    env: { ...process.env, PCDNAV_UI_ROOT: root, PCDNAV_UI_USER_DATA: userData }, windowsHide: true,
  });
  child.stdout.on('data', data => { stdout = (stdout + data).slice(-8000); });
  child.stderr.on('data', data => { stderr = (stderr + data).slice(-8000); });
  let browser;
  try {
    browser = await connect(playwright, port, child, () => `${stdout}\n${stderr}`);
    return { child, browser, page: await pageFor(browser) };
  } catch (error) {
    await disposeFailedLaunch(browser, child);
    throw error;
  }
}

async function main() {
  fs.mkdirSync(output, { recursive: true });
  const playwright = requirePlaywright();
  const map = process.env.PCDNAV_UI_MAP || defaultMap;
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-backends-ui-'));
  const userData = path.join(temporary, 'user-data');
  const wrapper = path.join(temporary, 'electron-wrapper.js');
  fs.writeFileSync(wrapper, [
    "'use strict';", "const { app } = require('electron');", "const fs = require('fs');", "const path = require('path');",
    "fs.mkdirSync(process.env.PCDNAV_UI_USER_DATA, { recursive: true });",
    "app.setPath('userData', process.env.PCDNAV_UI_USER_DATA);",
    "require(path.join(process.env.PCDNAV_UI_ROOT, 'electron_app', 'main.js'));", '',
  ].join('\n'), 'utf8');
  const summary = { validatedAt: new Date().toISOString(), map, output, backends: [], error: '' };
  const startupOnly = process.env.PCDNAV_UI_STARTUP_ONLY === '1';
  const settingsOnly = process.env.PCDNAV_UI_SETTINGS_ONLY === '1';
  const summaryFile = startupOnly ? 'ui_startup_check.json' : settingsOnly ? 'ui_settings_check.json' : 'ui_check.json';
  let session;
  try {
    session = await launch(playwright, wrapper, userData);
    if (startupOnly) {
      const layout = await session.page.evaluate(() => {
        const backend = document.getElementById('groundBackend');
        const build = document.getElementById('btnBuild');
        const canvas = document.getElementById('cvNav');
        const rect = canvas.getBoundingClientRect();
        return {
          settingsReady: window.pcdnavMVC.controller.getState().settingsReady,
          settings: document.getElementById('settingsStatus').textContent,
          backendBeforeBuild: !!(backend.compareDocumentPosition(build) & Node.DOCUMENT_POSITION_FOLLOWING),
          backend: backend.value, canvas: { cssWidth: rect.width, cssHeight: rect.height,
            pixelsWidth: canvas.width, pixelsHeight: canvas.height, ratio: devicePixelRatio },
        };
      });
      if (!layout.settingsReady || !layout.backendBeforeBuild || layout.backend !== 'local' ||
          layout.canvas.pixelsWidth !== Math.floor(layout.canvas.cssWidth * layout.canvas.ratio) ||
          layout.canvas.pixelsHeight !== Math.floor(layout.canvas.cssHeight * layout.canvas.ratio)) {
        throw new Error('初始窗口控件顺序、配置读取或画布 CSS 像素比例无效');
      }
      await session.page.locator('#mapSettings').evaluate(element => { element.open = true; });
      await session.page.locator('#backendSettings').evaluate(element => { element.open = true; });
      for (const backend of backends) {
        await session.page.locator('#groundBackend').selectOption(backend.id);
        const visible = await session.page.evaluate(() => [...document.querySelectorAll('[data-ground-backend]')]
          .filter(element => !element.hidden).map(element => element.dataset.groundBackend));
        if (visible.length !== 1 || visible[0] !== backend.id) throw new Error(`${backend.id} 参数折叠区未正确显示`);
      }
      await session.page.locator('#groundBackend').selectOption('local');
      await session.page.screenshot({ path: path.join(output, '00_ui_startup.png') });
      summary.startup = layout;
      return;
    }
    if (settingsOnly) {
      await session.page.locator('#mapSettings').evaluate(element => { element.open = true; });
      await session.page.locator('#backendSettings').evaluate(element => { element.open = true; });
      await session.page.locator('#groundBackend').selectOption('grid_map');
      await session.page.locator('#gridClusterTolerance').fill('.17');
      await session.page.locator('#gridMinClusterPoints').fill('3');
      await session.page.locator('#groundBackend').selectOption('csf');
      await session.page.locator('#csfResolution').fill('.4');
      await session.page.locator('#csfThreshold').fill('.1');
      await session.page.locator('#csfRigidness').fill('3');
      await session.page.locator('#csfIterations').fill('700');
      await session.page.locator('#csfSlopeSmoothing').setChecked(false);
      await session.page.locator('[data-panel="dbg"]').click();
      await session.page.locator('#stageSel').selectOption('terrain');
      await session.page.locator('input[data-region="1"]').setChecked(false);
      await session.page.locator('#roi').fill('0,0,1,1');
      await session.page.waitForTimeout(800);
      await closeApplication(session.page, session.browser, session.child);
      session = await launch(playwright, wrapper, userData);
      const restored = await session.page.evaluate(() => ({
        backend: document.getElementById('groundBackend').value,
        csfResolution: document.getElementById('csfResolution').value,
        csfThreshold: document.getElementById('csfThreshold').value,
        csfRigidness: document.getElementById('csfRigidness').value,
        csfIterations: document.getElementById('csfIterations').value,
        csfSlopeSmoothing: document.getElementById('csfSlopeSmoothing').checked,
        terrain: document.getElementById('stageSel').value,
        lethal: document.querySelector('input[data-region="1"]').checked,
        pcd: document.getElementById('pcd').value,
        roi: document.getElementById('roi').value,
        start: document.getElementById('start').value,
        goal: document.getElementById('goal').value,
        via: document.getElementById('via').value,
        inspect: document.getElementById('inspect').value,
      }));
      if (restored.backend !== 'csf' || restored.csfResolution !== '.4' || restored.csfThreshold !== '.1' ||
          restored.csfRigidness !== '3' || restored.csfIterations !== '700' || restored.csfSlopeSmoothing ||
          restored.terrain !== 'terrain' || restored.lethal || restored.pcd || restored.roi || restored.start ||
          restored.goal || restored.via || restored.inspect) {
        throw new Error('重启后的 CSF 参数、显示选项或非持久化地图状态不符合预期');
      }
      await session.page.locator('#groundBackend').selectOption('grid_map');
      const restoredGrid = await session.page.evaluate(() => ({
        visible: !document.querySelector('[data-ground-backend="grid_map"]').hidden,
        clusterTolerance: document.getElementById('gridClusterTolerance').value,
        minClusterPoints: document.getElementById('gridMinClusterPoints').value,
      }));
      if (!restoredGrid.visible || restoredGrid.clusterTolerance !== '.17' || restoredGrid.minClusterPoints !== '3') {
        throw new Error('重启后的 grid_map 参数未分别恢复');
      }
      summary.settings = { restored, restoredGrid };
      await session.page.screenshot({ path: path.join(output, '06_settings_roundtrip.png') });
      return;
    }
    await setMap(session.page, map);
    for (const backend of backends) {
      const before = await session.page.evaluate(() => !!window.pcdnavMVC.controller.getState().navView);
      const built = await build(session.page, backend);
      if (before && !built.invalidated) throw new Error(`切换到 ${backend.id} 后仍允许复用旧地图`);
      const planned = await planWithMouse(session.page, backend);
      if (!planned.checks.every(check => check.valid) || !planned.success || !planned.reused) {
        throw new Error(`${backend.id} 点选预检或复用地图规划失败：${planned.message}`);
      }
      const vtk = await inspectVtk(session.page, backend);
      summary.backends.push({ id: backend.id, built, planned, vtk, invalidated: built.invalidated });
    }
    // 规划使用默认后端参数；最后单独改非默认 CSF 参数以验证持久化和地图失效。
    await session.page.locator('#mapSettings').evaluate(element => { element.open = true; });
    await session.page.locator('#backendSettings').evaluate(element => { element.open = true; });
    await session.page.locator('#groundBackend').selectOption('grid_map');
    await session.page.locator('#gridClusterTolerance').fill('.17');
    await session.page.locator('#gridMinClusterPoints').fill('3');
    await session.page.locator('#groundBackend').selectOption('csf');
    await session.page.locator('#csfResolution').fill('.4');
    await session.page.locator('#csfThreshold').fill('.1');
    await session.page.locator('#csfRigidness').fill('3');
    await session.page.locator('#csfIterations').fill('700');
    await session.page.locator('#csfSlopeSmoothing').setChecked(false);
    if (!await session.page.evaluate(() => window.pcdnavMVC.controller.getState().mapNeedsRebuild)) throw new Error('后端参数变化未使已建地图失效');
    await session.page.locator('#stageSel').selectOption('terrain');
    // 最后一轮 CSF 的参数与显示选项必须保存；地图、ROI 和路径点故意填入后验证不会恢复。
    await session.page.locator('#roi').fill('0,0,1,1');
    await session.page.waitForTimeout(800);
    await closeApplication(session.page, session.browser, session.child);
    session = await launch(playwright, wrapper, userData);
    const restored = await session.page.evaluate(() => ({
      backend: document.getElementById('groundBackend').value,
      csfResolution: document.getElementById('csfResolution').value,
      csfThreshold: document.getElementById('csfThreshold').value,
      csfRigidness: document.getElementById('csfRigidness').value,
      csfIterations: document.getElementById('csfIterations').value,
      csfSlopeSmoothing: document.getElementById('csfSlopeSmoothing').checked,
      terrain: document.getElementById('stageSel').value,
      lethal: document.querySelector('input[data-region="1"]').checked,
      pcd: document.getElementById('pcd').value, roi: document.getElementById('roi').value,
      start: document.getElementById('start').value, goal: document.getElementById('goal').value,
      via: document.getElementById('via').value, inspect: document.getElementById('inspect').value,
    }));
    summary.restored = restored;
    if (restored.backend !== 'csf' || restored.csfResolution !== '.4' || restored.csfThreshold !== '.1' ||
        restored.csfRigidness !== '3' || restored.csfIterations !== '700' || restored.csfSlopeSmoothing ||
        restored.terrain !== 'terrain' || restored.lethal || restored.pcd || restored.roi || restored.start ||
        restored.goal || restored.via || restored.inspect) {
      throw new Error('重启后的参数/显示或非持久化地图状态不符合预期');
    }
    await session.page.locator('#groundBackend').selectOption('grid_map');
    const restoredGrid = await session.page.evaluate(() => ({
      visible: !document.querySelector('[data-ground-backend="grid_map"]').hidden,
      clusterTolerance: document.getElementById('gridClusterTolerance').value,
      minClusterPoints: document.getElementById('gridMinClusterPoints').value,
    }));
    summary.restoredGrid = restoredGrid;
    if (!restoredGrid.visible || restoredGrid.clusterTolerance !== '.17' || restoredGrid.minClusterPoints !== '3') {
      throw new Error('重启后的 grid_map 参数未分别恢复');
    }
    await session.page.screenshot({ path: path.join(output, '05_restarted_settings.png') });
  } catch (error) {
    summary.error = error.stack || error.message || String(error);
    throw error;
  } finally {
    if (session) await closeApplication(session.page, session.browser, session.child);
    writeSummary(summary, summaryFile);
    const resolved = path.resolve(temporary);
    if (path.dirname(resolved) === path.resolve(os.tmpdir()) && path.basename(resolved).startsWith('pcdnav-backends-ui-')) {
      try { fs.rmSync(resolved, { recursive: true, force: true }); }
      catch (error) { console.error(`临时目录清理警告：${error.message}`); }
    }
  }
}

main().then(() => console.log(`三后端 Electron 验收通过：${output}`)).catch((error) => {
  console.error(`三后端 Electron 验收失败：${error.stack || error.message}`);
  process.exitCode = 1;
});
