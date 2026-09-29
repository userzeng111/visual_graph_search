'use strict';

// 真实 Electron 端到端复测：park 本地后端构建一次，再复用地图连续规划并等到 VTK 图像解码。
const childProcess = require('child_process');
const crypto = require('crypto');
const fs = require('fs');
const net = require('net');
const os = require('os');
const path = require('path');

const root = path.resolve(__dirname, '..');
const output = path.resolve(process.env.PCDNAV_REFRESH_OUTPUT || process.argv[2] ||
  path.join(root, 'native_nav', 'validation', 'pipeline_20260929', 'performance'));
const map = path.join(root, 'PCD', 'maps', 'lio_park_GlobalMap.pcd');
const routeFile = path.join(root, 'native_nav', 'validation', 'low_obstacle_20260928', 'park_manual', 'path.json');
const electron = process.env.PCDNAV_ELECTRON || 'D:\\DevTools\\electron\\node_modules\\electron\\dist\\electron.exe';
const playwrightPath = process.env.PCDNAV_PLAYWRIGHT ||
  'C:\\Users\\曾云飞\\AppData\\Local\\npm-cache\\_npx\\31e32ef8478fbf80\\node_modules\\playwright';
const label = (process.env.PCDNAV_REFRESH_LABEL || 'after_exact').replace(/[^a-z0-9_-]/gi, '_');
const baselinePath = process.env.PCDNAV_REFRESH_BASELINE ||
  path.join(root, 'native_nav', 'validation', 'mvc_refresh_20260929', 'baseline.json');
const resultPath = path.join(output, `${label}.json`);
const records = path.join(output, `${label}_metrics.jsonl`);
const pipelineConfig = require(path.join(root, 'electron_app', 'pipeline_config.js'));

function coordinateText(point) {
  const x = Number(point?.x), y = Number(point?.y);
  if (!Number.isFinite(x) || !Number.isFinite(y)) throw new Error('基准路径点不是有限坐标');
  return `${x},${y}`;
}

function parseCoordinateText(text) {
  if (typeof text !== 'string') return null;
  const values = text.split(',').map(value => value.trim());
  if (values.length < 2 || values.length > 3) return null;
  const x = Number(values[0]), y = Number(values[1]);
  if (!Number.isFinite(x) || !Number.isFinite(y) ||
      (values.length === 3 && values[2].toLowerCase() !== 'auto' && !Number.isFinite(Number(values[2])))) return null;
  return { x, y };
}

function hasAutoYaw(text) {
  const values = String(text).split(',');
  return values.length === 2 || (values.length === 3 && values[2].trim().toLowerCase() === 'auto');
}

function readBaselinePlan() {
  if (!fs.existsSync(baselinePath)) throw new Error(`找不到性能基线：${baselinePath}`);
  const baseline = JSON.parse(fs.readFileSync(baselinePath, 'utf8'));
  const options = baseline.planOptions || baseline.actualPlanOptions;
  const optionStart = parseCoordinateText(options?.start);
  const optionGoal = parseCoordinateText(options?.goal);
  if (optionStart && optionGoal) return { baseline, start: optionStart, goal: optionGoal,
    source: 'baseline.planOptions', autoYaw: hasAutoYaw(options.start) && hasAutoYaw(options.goal) };

  const pathJson = baseline.exportDir && path.join(baseline.exportDir, 'path.json');
  if (pathJson && fs.existsSync(pathJson)) {
    const result = JSON.parse(fs.readFileSync(pathJson, 'utf8'));
    const checks = (result.checks || []).filter(check => check?.requested && check.explicit_yaw === false);
    if (checks.length >= 2) return { baseline, start: checks[0].requested,
      goal: checks[checks.length - 1].requested, source: `${pathJson} checks[].requested`, autoYaw: true };
  }
  throw new Error('基线没有记录实际提交的起终点；拒绝用路线文件理论点代替规划输入');
}

const baselinePlan = readBaselinePlan();
const exactStart = coordinateText(baselinePlan.start);
const exactGoal = coordinateText(baselinePlan.goal);

function now() { return Number(process.hrtime.bigint()) / 1e6; }
function record(event, data = {}) {
  fs.appendFileSync(records, JSON.stringify({ t: now(), event, ...data }) + '\n', 'utf8');
}
function wait(ms) { return new Promise(resolve => setTimeout(resolve, ms)); }
function freePort() {
  return new Promise((resolve, reject) => {
    const server = net.createServer();
    server.once('error', reject);
    server.listen(0, '127.0.0.1', () => {
      const port = server.address().port;
      server.close(error => error ? reject(error) : resolve(port));
    });
  });
}
async function connect(playwright, port, child) {
  for (let i = 0; i < 180; ++i) {
    if (child.exitCode !== null) throw new Error(`Electron 提前退出：${child.exitCode}`);
    try { return await playwright.chromium.connectOverCDP(`http://127.0.0.1:${port}`); }
    catch (_) { await wait(500); }
  }
  throw new Error('Electron 调试端口连接超时');
}
async function pageFor(browser) {
  for (let i = 0; i < 120; ++i) {
    const page = browser.contexts().flatMap(context => context.pages()).find(p => p.url().startsWith('file:'));
    if (page) {
      await page.waitForLoadState('domcontentloaded');
      await page.waitForFunction(() => window.pcdnavMVC?.controller?.getState()?.settingsReady === true,
        null, { timeout: 30000 });
      return page;
    }
    await wait(250);
  }
  throw new Error('未找到 Electron 主窗口');
}
async function close(page, browser, child) {
  if (child.exitCode === null) {
    try { await page.evaluate(() => window.close()); } catch (_) { /* 窗口可能已关闭。 */ }
    for (let i = 0; i < 100 && child.exitCode === null; ++i) await wait(100);
  }
  await browser.close().catch(() => {});
  if (child.exitCode === null) child.kill();
}
async function sha256(file) {
  const hash = crypto.createHash('sha256');
  for await (const chunk of fs.createReadStream(file)) hash.update(chunk);
  return hash.digest('hex');
}
function installPageMetrics(page) {
  return page.evaluate(() => {
    const metrics = window.__refreshMetrics = { phase: 'setup', events: [], longTasks: [], bridgeWritable: false };
    metrics.canvasCreates = 0;
    const add = (event, data = {}) => metrics.events.push({ t: performance.now(), phase: metrics.phase, event, ...data });
    const wrap = (object, key, event) => {
      const original = object?.[key];
      if (typeof original !== 'function') return;
      object[key] = function (...args) {
        const started = performance.now();
        const result = original.apply(this, args);
        add(event, { duration_ms: performance.now() - started });
        return result;
      };
    };
    const bridge = window.pcdnav;
    if (bridge && typeof bridge.runPipeline === 'function') {
      const original = bridge.runPipeline.bind(bridge);
      try {
        bridge.runPipeline = async (...args) => {
          const started = performance.now();
          const result = await original(...args);
          const duration_ms = performance.now() - started;
          const payload = result?.payload;
          add('ipc_runPipeline_done', {
            duration_ms, ok: result?.ok, reusedMap: result?.reusedMap,
            payload_cells: payload?.meta?.rows * payload?.meta?.cols || 0,
            path_count: payload?.path?.length || result?.planResult?.points?.length || 0,
            top_keys: Object.keys(result || {}),
          });
          return result;
        };
        metrics.bridgeWritable = bridge.runPipeline !== original;
      } catch (_) { metrics.bridgeWritable = false; }
    }
    const mvc = window.pcdnavMVC;
    const createElement = document.createElement.bind(document);
    document.createElement = function (name, ...args) {
      if (String(name).toLowerCase() === 'canvas') metrics.canvasCreates++;
      return createElement(name, ...args);
    };
    wrap(mvc?.model, 'setCostmapResult', 'model_setCostmapResult');
    wrap(mvc?.view, 'drawNav', 'view_drawNav');
    wrap(mvc?.view, 'drawDebug', 'view_drawDebug');
    wrap(mvc?.view, 'showVtkFrame', 'view_showVtkFrame');
    const vtkCanvas = document.getElementById('cvDbg');
    vtkCanvas?.addEventListener('load', () => add('vtk_image_load'));
    try {
      new PerformanceObserver(list => list.getEntries().forEach(entry =>
        metrics.longTasks.push({ start: entry.startTime, duration_ms: entry.duration })))
        .observe({ type: 'longtask', buffered: true });
    } catch (_) { /* 部分 Electron Chromium 版本没有 Long Tasks API。 */ }
    return { bridgeWritable: metrics.bridgeWritable };
  });
}
async function clickMapPoint(page, role, point) {
  await page.locator('#pickMode').selectOption(role);
  const target = await page.evaluate(([x, y]) => {
    const [px, py] = window.pcdnavMVC.view.worldToPix(x, y);
    const rect = document.getElementById('cvNav').getBoundingClientRect();
    return { x: rect.left + px / devicePixelRatio, y: rect.top + py / devicePixelRatio };
  }, [point.x, point.y]);
  await page.mouse.click(target.x, target.y);
}

async function waitForDecodedVtk(page, after = null) {
  await page.waitForFunction((minimum) => {
    const state = window.pcdnavMVC?.controller?.getState();
    if (!state || state.vtkFrameSequence < 0) return false;
    return !minimum || state.vtkFrameGeneration === minimum.generation &&
      state.vtkFrameSequence > minimum.sequence;
  }, after, { timeout: 30000 });
  await page.locator('#cvDbg').evaluate(async (image) => {
    if (!image.complete || image.naturalWidth === 0) {
      await new Promise((resolve, reject) => {
        image.addEventListener('load', resolve, { once: true });
        image.addEventListener('error', () => reject(new Error('VTK图像加载失败')), { once: true });
      });
    }
    if (typeof image.decode === 'function') await image.decode();
  });
  return page.evaluate(() => {
    const state = window.pcdnavMVC.controller.getState();
    const image = document.getElementById('cvDbg');
    return { generation: state.vtkFrameGeneration, sequence: state.vtkFrameSequence,
      decoded: image.complete && image.naturalWidth > 0, src: image.currentSrc || image.src };
  });
}

async function main() {
  fs.mkdirSync(output, { recursive: true });
  fs.writeFileSync(records, '', 'utf8');
  if (!fs.existsSync(map) || !fs.existsSync(routeFile) || !fs.existsSync(electron)) {
    throw new Error('park 地图、基准路径或 Electron 可执行文件不存在');
  }
  const playwright = require(playwrightPath);
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-refresh-'));
  const userData = path.join(temporary, 'user-data');
  const wrapper = path.join(temporary, 'electron-wrapper.js');
  const rootForWrapper = JSON.stringify(root);
  const metricsForWrapper = JSON.stringify(records);
  fs.writeFileSync(wrapper, [
    "'use strict';",
    'const fs = require("fs");',
    `const root = ${rootForWrapper};`,
    `const metricsFile = ${metricsForWrapper};`,
    'const now = () => Number(process.hrtime.bigint()) / 1e6;',
    'const record = (event, data = {}) => fs.appendFileSync(metricsFile, JSON.stringify({t:now(),event,...data}) + "\\n", "utf8");',
    'const { app } = require("electron");',
    'fs.mkdirSync(process.env.PCDNAV_REFRESH_USER_DATA, {recursive:true});',
    'app.setPath("userData", process.env.PCDNAV_REFRESH_USER_DATA);',
    'const pipeline = require(root + "/electron_app/services/pipeline_data.js");',
    'for (const key of ["readExport", "readNativeExport"]) { const old = pipeline[key]; pipeline[key] = function (...args) { const started = now(); const value = old.apply(this,args); record(key,{duration_ms:now()-started,cells:value?.payload?.meta?.rows*value?.payload?.meta?.cols||0,stage_points:Object.fromEntries(Object.entries(value?.stages||{}).map(([name,p])=>[name,p?.xs?.length||0]))}); return value; }; }',
    'const { PcdNavigationService } = require(root + "/electron_app/services/pcd_navigation_service.js");',
    'const proto = PcdNavigationService.prototype;',
    'for (const key of ["runPipeline", "queueNavigation", "publishLatestFrame"]) { const old = proto[key]; proto[key] = async function (...args) { const started=now(); const details=key==="queueNavigation"?{mode:args[1]}:{}; if(key==="runPipeline"){const ctx=args[1]||{};const log=ctx.onLog||(()=>{});const frame=ctx.onFrame||(()=>{});record("runPipeline_start",{options:args[0]});args[1]={...ctx,onLog:text=>{record("service_onLog",{text:String(text).slice(0,160)});log(text);},onFrame:value=>{record("service_onFrame",{sequence:value?.sequence,image_chars:value?.image?.length||0});frame(value);}};} try {const result=await old.apply(this,args);const extra=key==="queueNavigation"?{elapsed_ms:result?.elapsed_ms,ok:result?.ok,points:result?.points?.length||0,checks:result?.checks?.length||0}:key==="runPipeline"?{ok:result?.ok,reusedMap:result?.reusedMap,payload_cells:result?.payload?.meta?.rows*result?.payload?.meta?.cols||0,top_keys:Object.keys(result||{}),exportDir:result?.exportDir}:{};record(key+"_done",{...details,duration_ms:now()-started,...extra});return result;}catch(error){record(key+"_error",{...details,duration_ms:now()-started,message:error.message});throw error;}}; }',
    'require(root + "/electron_app/main.js");',
    '',
  ].join('\n'), 'utf8');

  const port = await freePort();
  let stdout = '', stderr = '';
  const child = childProcess.spawn(electron, [`--remote-debugging-port=${port}`, wrapper], {
    cwd: root, windowsHide: true,
    env: { ...process.env, PCDNAV_REFRESH_USER_DATA: userData },
  });
  child.stdout.on('data', data => { stdout = (stdout + data).slice(-8000); });
  child.stderr.on('data', data => { stderr = (stderr + data).slice(-8000); });
  let browser;
  let page;
  try {
    browser = await connect(playwright, port, child);
    page = await pageFor(browser);
    const installed = await installPageMetrics(page);
    await page.evaluate(pcd => {
      document.getElementById('pcd').value = pcd;
      document.getElementById('pcd').title = pcd;
      document.getElementById('mapName').textContent = `当前地图：${pcd.split(/[\\/]/).pop()}`;
    }, map);
    const buildStart = await page.evaluate(pcd => {
      const { model, view } = window.pcdnavMVC;
      model.state.pcd = pcd;
      model.setFormSnapshot(view.readForm());
      window.__refreshMetrics.phase = 'build';
      return { t: performance.now(), options: model.pipelineOptions(false, true) };
    }, map);
    await page.locator('#btnBuild').click();
    await page.waitForFunction(() => !window.pcdnavMVC.controller.getState().running &&
      !!window.pcdnavMVC.controller.getState().navView, null, { timeout: 240000 });
    await page.evaluate(() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve))));
    const buildReport = await page.evaluate(start => ({
      duration_ms: performance.now() - start.t,
      options: start.options,
      status: document.getElementById('statusNav').textContent,
      backend: window.pcdnavMVC.controller.getState().navView?.meta?.backend_id,
      cells: window.pcdnavMVC.controller.getState().navView?.meta?.rows * window.pcdnavMVC.controller.getState().navView?.meta?.cols,
      events: window.__refreshMetrics.events.filter(event => event.phase === 'build'),
    }), buildStart);
    if (buildReport.backend !== 'local') throw new Error(`预期 local 后端，实为 ${buildReport.backend}`);
    const route = JSON.parse(fs.readFileSync(routeFile, 'utf8'));
    const waypoints = route.waypoints?.length >= 2 ? route.waypoints : route.points;
    if (!Array.isArray(waypoints) || waypoints.length < 2) throw new Error('基准路径文件缺少起终点');
    await clickMapPoint(page, 'start', waypoints[0]);
    await clickMapPoint(page, 'goal', waypoints[waypoints.length - 1]);
    await page.waitForFunction(() => !window.pcdnavMVC.controller.getState().mapNeedsRebuild &&
      window.pcdnavMVC.controller.getState().waypointChecks.length >= 2, null, { timeout: 30000 });
    await page.locator('#start').fill(exactStart);
    await page.locator('#goal').fill(exactGoal);
    const exactInputs = { start: exactStart, goal: exactGoal };
    await page.waitForFunction(({ start, goal }) => {
      const state = window.pcdnavMVC.controller.getState();
      const expected = [start.split(',').map(Number), goal.split(',').map(Number)];
      return !state.running && state.waypointChecks.length >= 2 && expected.every((xy, index) => {
        const requested = state.waypointChecks[index]?.requested;
        return requested && requested.x === xy[0] && requested.y === xy[1];
      });
    }, exactInputs, { timeout: 30000 });
    const planOptions = await page.evaluate(() => {
      const { model, view } = window.pcdnavMVC;
      model.state.pcd = document.getElementById('pcd').value;
      model.setWaypoints({ start: document.getElementById('start').value,
        goal: document.getElementById('goal').value, via: document.getElementById('via').value,
        inspect: document.getElementById('inspect').value });
      model.setFormSnapshot(view.readForm());
      return model.pipelineOptions(false, false);
    });
    if (planOptions.start !== exactStart || planOptions.goal !== exactGoal ||
        exactStart.split(',').length !== 2 || exactGoal.split(',').length !== 2) {
      throw new Error('表单没有保持基线原始 x,y 自动航向输入');
    }
    await waitForDecodedVtk(page);
    const plans = [];
    for (let trial = 1; trial <= 3; ++trial) {
      await waitForDecodedVtk(page);
      const beforeLog = await page.locator('#log').evaluate(element => element.textContent.length);
      const start = await page.evaluate(trialNumber => {
        window.__refreshMetrics.phase = `plan${trialNumber}`;
        window.__refreshMetrics.events = [];
        window.__refreshMetrics.longTasks = [];
        const state = window.pcdnavMVC.controller.getState();
        window.__refreshMetrics.mapAtPlanStart = state.navView;
        const image = document.getElementById('cvDbg');
        return { t: performance.now(), frame: state.vtkFrameSequence,
          generation: state.vtkFrameGeneration, canvasCreates: window.__refreshMetrics.canvasCreates,
          imageSrc: image.currentSrc || image.src };
      }, trial);
      await page.locator('#btnRun').click();
      await page.waitForFunction(({ beforeLog }) => !window.pcdnavMVC.controller.getState().running &&
        document.getElementById('log').textContent.length > beforeLog,
      { beforeLog }, { timeout: 120000 });
      await page.evaluate(() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve))));
      const paint = await page.evaluate(({ start, trial }) => {
        const state = window.pcdnavMVC.controller.getState();
        return {
          trial, click_to_paint_ms: performance.now() - start.t,
          algorithm_ms: state.navView?.result?.elapsed_ms,
          success: state.navView?.result?.success,
          path_points: state.navView?.path?.length,
          frame_before: start.frame, frame_after_paint: state.vtkFrameSequence,
          same_map_identity: state.navView === window.__refreshMetrics.mapAtPlanStart,
          canvas_creates_before: start.canvasCreates,
          canvas_creates_after: window.__refreshMetrics.canvasCreates,
          raster_cache_reused: state.navView === window.__refreshMetrics.mapAtPlanStart &&
            start.canvasCreates === window.__refreshMetrics.canvasCreates,
          status: document.getElementById('statusNav').textContent,
          events: window.__refreshMetrics.events,
          longTasks: window.__refreshMetrics.longTasks,
        };
      }, { start, trial });
      const decodedFrame = await waitForDecodedVtk(page, { generation: start.generation, sequence: start.frame });
      const vtk = await page.evaluate(({ start, decodedFrame }) => ({
        click_to_vtk_ms: performance.now() - start.t,
        frame_after_vtk: window.pcdnavMVC.controller.getState().vtkFrameSequence,
        vtk_image_decoded: decodedFrame.decoded,
        vtk_image_src_changed: decodedFrame.src !== start.imageSrc,
        vtk_generation: decodedFrame.generation,
        vtk_image_width: document.getElementById('cvDbg').naturalWidth,
      }), { start, decodedFrame });
      const report = { ...paint, ...vtk };
      plans.push(report);
      await page.screenshot({ path: path.join(output, `${label}_plan_${trial}.png`) });
      if (!report.success) throw new Error(`第 ${trial} 次复用规划失败：${report.status}`);
    }
    await page.screenshot({ path: path.join(output, `${label}_map_after.png`) });
    const nativeProcessMetrics = fs.readFileSync(records, 'utf8').trim().split(/\r?\n/).filter(Boolean).map(line => JSON.parse(line));
    const buildProcess = nativeProcessMetrics.find(item => item.event === 'runPipeline_done' && !item.reusedMap);
    const exportDir = buildProcess?.exportDir || nativeProcessMetrics
      .map(item => item.text?.match(/导出目录：(.+)/)?.[1]).find(Boolean);
    const artifactNames = ['meta.json', 'region.raw', 'base_region.raw', 'lethal.raw', 'inflated.raw',
      'layer_mask.raw', 'unclassified.raw', 'occupied.raw', 'ceiling_known.raw',
      'non_low_ceiling_known.raw', 'completion_kind.raw'];
    const costmapArtifacts = {};
    for (const name of artifactNames) {
      const file = exportDir && path.join(exportDir, name);
      if (!file || !fs.existsSync(file)) continue;
      costmapArtifacts[name] = { bytes: fs.statSync(file).size, sha256: await sha256(file) };
    }
    let baselineComparison = { baselinePath, available: false };
    if (fs.existsSync(baselinePath)) {
      const baseline = baselinePlan.baseline;
      const previous = Array.isArray(baseline.costmapArtifacts)
        ? Object.fromEntries(baseline.costmapArtifacts.map(item => [item.name, item]))
        : baseline.costmapArtifacts || {};
      const artifactNamesCompared = [...new Set([...Object.keys(previous), ...Object.keys(costmapArtifacts)])];
      const artifacts = Object.fromEntries(artifactNamesCompared.map(name => {
        const before = previous[name] || null;
        const after = costmapArtifacts[name] || null;
        return [name, { equal: !!before && !!after && before.sha256 === after.sha256,
          before_sha256: before?.sha256 || null, after_sha256: after?.sha256 || null }];
      }));
      const baselineOptions = pipelineConfig.normalize({
        ...(baseline.buildOptions || {}), ...(baseline.effectiveBuildDefaults || {}),
      });
      const currentOptions = pipelineConfig.normalize(planOptions);
      const submittedStart = parseCoordinateText(planOptions.start);
      const submittedGoal = parseCoordinateText(planOptions.goal);
      const coordinateError = (a, b) => ({
        x: Math.abs(Number(a?.x) - Number(b?.x)),
        y: Math.abs(Number(a?.y) - Number(b?.y)),
      });
      const startError = coordinateError(baselinePlan.start, submittedStart);
      const goalError = coordinateError(baselinePlan.goal, submittedGoal);
      const samePlanEndpoints = !!submittedStart && !!submittedGoal &&
        startError.x <= 1e-6 && startError.y <= 1e-6 &&
        goalError.x <= 1e-6 && goalError.y <= 1e-6;
      const sameAutoYawMode = baselinePlan.autoYaw && exactStart.split(',').length === 2 &&
        exactGoal.split(',').length === 2;
      baselineComparison = {
        baselinePath, available: true,
        sameMap: path.resolve(baseline.map || '').toLowerCase() === path.resolve(map).toLowerCase(),
        sameRoute: path.resolve(baseline.routeFile || '').toLowerCase() === path.resolve(routeFile).toLowerCase(),
        baselineInputSource: baselinePlan.source,
        samePlanEndpoints,
        sameAutoYawMode,
        samePlanInputs: samePlanEndpoints && sameAutoYawMode,
        baselineStart: baselinePlan.start,
        baselineGoal: baselinePlan.goal,
        submittedStart: planOptions.start,
        submittedGoal: planOptions.goal,
        startCoordinateAbsError: startError,
        goalCoordinateAbsError: goalError,
        samePipelineParameters: JSON.stringify(baselineOptions) === JSON.stringify(currentOptions),
        rawLayersMatch: artifactNamesCompared.filter(name => name.endsWith('.raw'))
          .every(name => artifacts[name]?.equal === true),
        artifacts,
      };
    }
    const result = { measuredAt: new Date().toISOString(), map, routeFile, planOptions,
      temporaryUserData: userData, exportDir, baselineComparison, costmapArtifacts,
      instrumentation: installed, build: buildReport, plans, nativeProcessMetrics,
      electronOutput: `${stdout}\n${stderr}` };
    fs.writeFileSync(resultPath, JSON.stringify(result, null, 2) + '\n', 'utf8');
    await close(page, browser, child);
    console.log(JSON.stringify({ resultPath, metricsPath: records, baselineComparison, build_ms: buildReport.duration_ms,
      plans: plans.map(item => ({ trial: item.trial, algorithm_ms: item.algorithm_ms,
        click_to_paint_ms: item.click_to_paint_ms, frame_before: item.frame_before,
        click_to_vtk_ms: item.click_to_vtk_ms, frame_after_vtk: item.frame_after_vtk,
        same_map_identity: item.same_map_identity, raster_cache_reused: item.raster_cache_reused,
        success: item.success })) }, null, 2));
  } catch (error) {
    if (browser && page) await close(page, browser, child);
    else if (child.exitCode === null) child.kill();
    throw error;
  }
}

main().catch(error => { console.error(error.stack || error); process.exitCode = 1; });
