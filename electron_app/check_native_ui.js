'use strict';

// 原生算法输出真实 Electron 验收：node electron_app/check_native_ui.js。
// 使用临时 userData，验证窗口不会读取或改写用户正式配置。
const childProcess = require('child_process');
const fs = require('fs');
const net = require('net');
const os = require('os');
const path = require('path');

const root = path.resolve(__dirname, '..');
const output = process.argv[2] ? path.resolve(process.argv[2]) : process.env.PCDNAV_UI_OUTPUT
  ? path.resolve(process.env.PCDNAV_UI_OUTPUT)
  : path.join(root, 'native_nav', 'validation', 'native_outputs_20260921', 'ui');
const defaultElectron = 'D:\\DevTools\\electron\\node_modules\\electron\\dist\\electron.exe';
const defaultPlaywright = 'C:\\Users\\曾云飞\\AppData\\Local\\npm-cache\\_npx\\31e32ef8478fbf80\\node_modules\\playwright';
const defaultMap = path.join(root, 'PCD', 'maps', 'lio_park_GlobalMap.pcd');
const expectedStages = {
  grid_map: ['raw', 'terrain'],
  csf: ['raw', 'terrain', 'segmentation', 'ground', 'obstacles'],
};

function requirePlaywright() {
  for (const candidate of [process.env.PCDNAV_PLAYWRIGHT, defaultPlaywright, 'playwright'].filter(Boolean)) {
    try { return require(candidate); } catch (_) { /* 继续检查下一个位置。 */ }
  }
  throw new Error('未找到 Playwright，请设置 PCDNAV_PLAYWRIGHT 为模块目录');
}

function electronPath() {
  const candidates = [process.env.PCDNAV_ELECTRON, defaultElectron,
    path.join(__dirname, 'node_modules', 'electron', 'dist', 'electron.exe')].filter(Boolean);
  const executable = candidates.find((candidate) => fs.existsSync(candidate));
  if (!executable) throw new Error('未找到 Electron，请设置 PCDNAV_ELECTRON 为 electron.exe 绝对路径');
  return executable;
}

function wait(milliseconds) {
  return new Promise((resolve) => setTimeout(resolve, milliseconds));
}

function freePort() {
  return new Promise((resolve, reject) => {
    const server = net.createServer();
    server.once('error', reject);
    server.listen(0, '127.0.0.1', () => {
      const address = server.address();
      server.close((error) => error ? reject(error) : resolve(address.port));
    });
  });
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
    const page = browser.contexts().flatMap((context) => context.pages())
      .find((candidate) => candidate.url().startsWith('file:'));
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

async function launch(playwright, wrapper, userData) {
  const port = await freePort();
  let stdout = '', stderr = '';
  const child = childProcess.spawn(electronPath(), [`--remote-debugging-port=${port}`, wrapper], {
    cwd: root,
    env: { ...process.env, PCDNAV_UI_ROOT: root, PCDNAV_UI_USER_DATA: userData },
    windowsHide: true,
  });
  child.stdout.on('data', (data) => { stdout = (stdout + data).slice(-8000); });
  child.stderr.on('data', (data) => { stderr = (stderr + data).slice(-8000); });
  let browser;
  try {
    browser = await connect(playwright, port, child, () => `${stdout}\n${stderr}`);
    return { child, browser, page: await pageFor(browser) };
  } catch (error) {
    await disposeFailedLaunch(browser, child);
    throw error;
  }
}

async function closeApplication(session) {
  if (!session || session.child.exitCode !== null) return;
  try { await session.page.evaluate(() => window.close()); } catch (_) { /* 窗口可能已退出。 */ }
  for (let attempt = 0; attempt < 100 && session.child.exitCode === null; ++attempt) await wait(100);
  await session.browser.close().catch(() => {});
  if (session.child.exitCode === null) session.child.kill();
}

async function disposeFailedLaunch(browser, child) {
  if (browser) {
    try {
      const page = browser.contexts().flatMap((context) => context.pages())
        .find((candidate) => candidate.url().startsWith('file:'));
      if (page) await page.evaluate(() => window.close());
    } catch (_) { /* 测试窗口可能尚未创建，继续结束本脚本启动的进程。 */ }
    await browser.close().catch(() => {});
  }
  for (let attempt = 0; attempt < 100 && child.exitCode === null; ++attempt) await wait(100);
  if (child.exitCode === null) child.kill();
  for (let attempt = 0; attempt < 100 && child.exitCode === null; ++attempt) await wait(100);
}

async function setMap(page, file) {
  if (!fs.existsSync(file)) throw new Error(`PCD 地图不存在：${file}`);
  await page.evaluate((pcd) => {
    document.getElementById('pcd').value = pcd;
    document.getElementById('pcd').title = pcd;
    document.getElementById('mapName').textContent = `当前地图：${pcd.split(/[\\/]/).pop()}`;
  }, file);
}

async function diagnostics(page, name) {
  const state = await page.evaluate(() => {
    const ui = window.pcdnavMVC.controller.getState();
    return {
    running: ui.running,
    hasCostmap: !!ui.navView,
    nativeBackend: ui.nativeView?.meta?.backend_id || '',
    status: document.getElementById('statusNav').textContent,
    log: document.getElementById('log').textContent.slice(-5000),
  }; });
  const screenshot = path.join(output, name);
  await page.screenshot({ path: screenshot }).catch(() => {});
  return { ...state, screenshot };
}

function diagnosticText(state) {
  return `状态：${state.status || '无'}；运行中：${state.running}；代价地图：${state.hasCostmap}；` +
    `原生后端：${state.nativeBackend || '无'}；日志：${state.log || '无'}`;
}

async function vtkState(page) {
  return page.evaluate(() => ({ sequence: window.pcdnavMVC.controller.getState().vtkFrameSequence,
    src: document.getElementById('cvDbg').src }));
}

async function waitFrame(page, before, name, minimumSequence = before.sequence + 1) {
  try {
    for (let attempt = 0; attempt < 4; ++attempt) {
      await page.waitForFunction(({ sequence, src, minimumSequence }) => {
        const state = window.pcdnavMVC.controller.getState();
        const image = document.getElementById('cvDbg');
        const idle = !state.vtkBusy && !state.vtkScheduled && !state.vtkNeedView &&
          !state.vtkDirect && !state.vtkWheel && !state.vtkDrag;
        return idle && state.vtkFrameSequence >= minimumSequence &&
          state.vtkFrameSequence > sequence && image.src !== src &&
          image.complete && image.naturalWidth > 0;
      }, { ...before, minimumSequence }, { timeout: 45000 });

      const decoded = await page.locator('#cvDbg').evaluate(async (image) => {
        const src = image.src;
        const sequence = window.pcdnavMVC.controller.getState().vtkFrameSequence;
        await image.decode();
        const state = window.pcdnavMVC.controller.getState();
        return {
          stable: image.src === src && state.vtkFrameSequence === sequence &&
            !state.vtkBusy && !state.vtkScheduled && !state.vtkNeedView &&
            !state.vtkDirect && !state.vtkWheel && !state.vtkDrag &&
            image.complete && image.naturalWidth > 0,
          sequence,
          src,
        };
      });
      if (decoded.stable && decoded.sequence > before.sequence && decoded.src !== before.src) return;
    }
    throw new Error('图像帧在解码期间仍有更新，无法确认最终帧');
  } catch (error) {
    const state = await diagnostics(page, `99_${name}_frame_failure.png`);
    throw new Error(`原生 VTK ${name} 未完成新帧队列或图像解码：${diagnosticText(state)}；${error.message || error}`);
  }
}

async function openPipeline(page) {
  await page.locator('[data-side-panel="pipeline"]').click();
  await page.locator('details[id^="pipeline-stage-"]').evaluateAll(elements => {
    for (const element of elements) element.open = true;
  });
}

async function nativeRun(page, backend) {
  await openPipeline(page);
  await page.locator('#groundBackend').selectOption(backend);
  if (await page.locator('#btnNativeOutput').isDisabled()) throw new Error(`${backend} 原生输出入口被错误禁用`);
  // 原生模式必须忽略 ROI、车辆与路径输入；保留此值用于界面层回归。
  await page.locator('#roi').fill('49,-52,60,-50');
  await page.locator('#noiseFilterEnabled').setChecked(false);
  await page.locator('#groundNormalizationEnabled').setChecked(false);
  await page.locator('[data-side-panel="waypoints"]').click();
  await page.locator('#start').fill('49.85,-51.92');
  await page.locator('#goal').fill('59.45,-51.92');
  await openPipeline(page);
  await page.locator('#btnNativeOutput').click();
  try {
    await page.waitForFunction((id) => {
      const ui = window.pcdnavMVC.controller.getState();
      return !ui.running && !ui.navView && ui.nativeView?.meta?.backend_id === id;
    }, backend,
      { timeout: 300000 });
  } catch (_) {
    const state = await diagnostics(page, `99_${backend}_native_failure.png`);
    throw new Error(`${backend} 原生输出没有建立独立会话：${diagnosticText(state)}`);
  }
  const result = await page.evaluate(() => {
    const native = window.pcdnavMVC.controller.getState().nativeView;
    return {
    meta: native.meta,
    stages: native.stages,
    enabledStages: [...document.querySelectorAll('#stageSel option')].filter((option) => !option.disabled).map((option) => option.value),
    runDisabled: document.getElementById('btnRun').disabled,
    autoDisabled: document.getElementById('btnAuto').disabled,
    start: document.getElementById('start').value,
    goal: document.getElementById('goal').value,
    status: document.getElementById('statusNav').textContent,
  }; });
  if (result.meta?.mode !== 'native_output' || result.meta?.backend_id !== backend ||
      JSON.stringify(result.stages) !== JSON.stringify(expectedStages[backend]) ||
      JSON.stringify(result.enabledStages) !== JSON.stringify(expectedStages[backend]) ||
      !result.runDisabled || !result.autoDisabled || result.start || result.goal ||
      !result.status.includes('非车辆代价地图') || !Number.isFinite(result.meta?.counts?.raw) || result.meta.counts.raw < 100000) {
    throw new Error(`${backend} 原生结果、阶段范围或规划禁用状态无效`);
  }
  await page.waitForFunction(() => window.pcdnavMVC.controller.getState().vtkFrameSequence >= 2 &&
    document.getElementById('cvDbg').complete && document.getElementById('cvDbg').naturalWidth > 0,
    null, {timeout:30000});
  await waitFrame(page, { sequence: -1, src: '' }, `${backend}_initial`, 2);
  await page.screenshot({ path: path.join(output, `01_${backend}_native_result.png`) });
  for (const stage of expectedStages[backend]) {
    const before = await vtkState(page);
    await page.locator('#stageSel').selectOption(stage);
    await waitFrame(page, before, `${backend}_${stage}`);
    await page.screenshot({ path: path.join(output, `02_${backend}_${stage}.png`) });
  }
  const image = page.locator('#cvDbg');
  const box = await image.boundingBox();
  if (!box) throw new Error('无法定位原生内嵌 VTK 图像');
  const rotate = await vtkState(page);
  await page.mouse.move(box.x + box.width * .5, box.y + box.height * .5);
  await page.mouse.down();
  await page.mouse.move(box.x + box.width * .6, box.y + box.height * .57, { steps: 4 });
  await page.mouse.up();
  await waitFrame(page, rotate, `${backend}_rotate`);
  const pan = await vtkState(page);
  await page.keyboard.down('Shift');
  await page.mouse.down();
  await page.mouse.move(box.x + box.width * .54, box.y + box.height * .48, { steps: 3 });
  await page.mouse.up();
  await page.keyboard.up('Shift');
  await waitFrame(page, pan, `${backend}_pan`);
  const zoom = await vtkState(page);
  await page.mouse.wheel(0, 180);
  await waitFrame(page, zoom, `${backend}_zoom`);
  if (await page.locator('input[data-region]:visible').count() !== 0 || await page.locator('#vtkTop').isVisible()) {
    throw new Error('原生结果不应显示车辆代价类别或代价图顶视入口');
  }
  if (backend === 'csf') {
    const before = await vtkState(page);
    await page.locator('#stageSel').selectOption('segmentation');
    await waitFrame(page,before,'csf_segmentation_overlay');
    for (const bit of [1,2]) {
      const overlay=page.locator(`input[data-overlay="${bit}"]`);
      if (!await overlay.isChecked()) {
        const enable=await vtkState(page);await overlay.setChecked(true);
        await waitFrame(page,enable,`csf_overlay_${bit}_enable`);
      }
      const hide=await vtkState(page);await overlay.setChecked(false);
      await waitFrame(page,hide,`csf_overlay_${bit}_hide`);
      const restore=await vtkState(page);await overlay.setChecked(true);
      await waitFrame(page,restore,`csf_overlay_${bit}_restore`);
    }
  } else if (await page.locator('input[data-overlay]:visible').count() !== 0) {
    throw new Error('grid_map 原生结果不应显示无效的叠加选项');
  }
  await page.screenshot({ path: path.join(output, `03_${backend}_interactive.png`) });
  return result;
}

async function recoverCostmap(page) {
  await openPipeline(page);
  await page.locator('#noiseFilterEnabled').setChecked(true);
  await page.locator('#groundNormalizationEnabled').setChecked(true);
  await page.locator('#groundBackend').selectOption('grid_map');
  await page.locator('#btnBuild').click();
  try {
    await page.waitForFunction(() => {
      const ui = window.pcdnavMVC.controller.getState();
      return !ui.running && !!ui.navView && !ui.nativeView;
    }, null, { timeout: 180000 });
  } catch (_) {
    const state = await diagnostics(page, '99_custom_costmap_failure.png');
    throw new Error(`原生输出后无法恢复定制代价地图：${diagnosticText(state)}`);
  }
  const recovered = await page.evaluate(() => ({
    runDisabled: document.getElementById('btnRun').disabled,
    autoDisabled: document.getElementById('btnAuto').disabled,
    costmapEnabled: !document.querySelector('#stageSel option[value="costmap"]').disabled,
    backend: window.pcdnavMVC.controller.getState().navView.meta.backend_id,
  }));
  if (recovered.runDisabled || recovered.autoDisabled || !recovered.costmapEnabled || recovered.backend !== 'grid_map') {
    throw new Error('回到定制代价地图后规划入口或阶段没有恢复');
  }
  // 导出完成不代表VTK首帧已显示；必须看到切换后的地图并验证会话仍可响应。
  await page.locator('#stageSel').selectOption('top');
  try {
    await page.waitForFunction(() => window.pcdnavMVC.controller.getState().vtkFrameSequence >= 1 &&
      document.getElementById('cvDbg').complete && document.getElementById('cvDbg').naturalWidth > 0 &&
      document.getElementById('stageInfo').textContent.includes('已显示 VTK 帧'), null, { timeout: 30000 });
    const before = await vtkState(page);
    await page.locator('#cvDbg').hover();
    await page.mouse.wheel(0, -120);
    await waitFrame(page, before, '定制地图缩放');
  } catch (_) {
    const state = await diagnostics(page, '99_custom_vtk_failure.png');
    throw new Error(`切回定制地图后VTK未恢复：${diagnosticText(state)}`);
  }
  recovered.vtk = await vtkState(page);
  await page.screenshot({ path: path.join(output, '04_custom_costmap_recovered.png') });
  return recovered;
}

async function main() {
  fs.mkdirSync(output, { recursive: true });
  const playwright = requirePlaywright();
  const map = process.env.PCDNAV_UI_MAP || defaultMap;
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-native-ui-'));
  const userData = path.join(temporary, 'user-data');
  const wrapper = path.join(temporary, 'electron-wrapper.js');
  fs.writeFileSync(wrapper, [
    "'use strict';", "const { app } = require('electron');", "const fs = require('fs');", "const path = require('path');",
    "fs.mkdirSync(process.env.PCDNAV_UI_USER_DATA, { recursive: true });",
    "app.setPath('userData', process.env.PCDNAV_UI_USER_DATA);",
    "require(path.join(process.env.PCDNAV_UI_ROOT, 'electron_app', 'main.js'));", '',
  ].join('\n'), 'utf8');
  const summary = { validatedAt: new Date().toISOString(), map, output, native: [], recovered: null, error: '' };
  let session;
  try {
    session = await launch(playwright, wrapper, userData);
    await setMap(session.page, map);
    for (const backend of ['grid_map', 'csf']) summary.native.push({ id: backend, result: await nativeRun(session.page, backend) });
    summary.recovered = await recoverCostmap(session.page);
  } catch (error) {
    summary.error = error.stack || error.message || String(error);
    throw error;
  } finally {
    if (session) await closeApplication(session);
    fs.writeFileSync(path.join(output, 'ui_native_check.json'), JSON.stringify(summary, null, 2) + '\n', 'utf8');
    const resolved = path.resolve(temporary);
    if (path.dirname(resolved) === path.resolve(os.tmpdir()) && path.basename(resolved).startsWith('pcdnav-native-ui-')) {
      try { fs.rmSync(resolved, { recursive: true, force: true }); }
      catch (error) { console.error(`临时目录清理警告：${error.message}`); }
    }
  }
}

main().then(() => console.log(`原生算法输出 Electron 验收通过：${output}`)).catch((error) => {
  console.error(`原生算法输出 Electron 验收失败：${error.stack || error.message}`);
  process.exitCode = 1;
});
