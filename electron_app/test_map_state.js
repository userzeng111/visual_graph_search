'use strict';

const assert = require('assert');
const fs = require('fs');
const path = require('path');
const vm = require('vm');

class Element {
  constructor(id, canvas = false, registry = null, tag = '') {
    this.id = id;
    this.tagName = tag;
    this.registry = registry;
    this.children = [];
    this.parentElement = null;
    this.hidden = false;
    this.open = false;
    this.attributes = new Map();
    this.value = '';
    this.textContent = '';
    this.title = '';
    this.disabled = false;
    this.checked = false;
    this.src = '';
    this.alt = '';
    this.scrollTop = 0;
    this.scrollHeight = 0;
    this.onclick = null;
    this.onchange = null;
    this.listeners = new Map();
    this.rect = { width: 640, height: 480, left: 0, top: 0 };
    this.labels = [];
    this.polygons = [];
    this.rectangles = [];
    this.paints = [];
    const classes = new Set();
    this.classList = {
      add(name) { classes.add(name); }, remove(name) { classes.delete(name); },
      contains(name) { return classes.has(name); },
      toggle(name, force = !classes.has(name)) { if (force) classes.add(name); else classes.delete(name); return force; },
    };
    this.dataset = {};
    this.selectedOptions = [{ text: '原始点云' }];
    this.width = canvas ? 640 : 0;
    this.height = canvas ? 480 : 0;
    this.context = {
      setTransform() {}, fillRect: (...args) => {
        this.rectangles.push(args); this.paints.push({ color: this.context.fillStyle, args });
      }, createImageData(width, height) {
        return { data: new Uint8ClampedArray(width * height * 4) };
      },
      putImageData() {}, drawImage() {}, beginPath: () => { this.currentPath = []; },
      moveTo: (x, y) => this.currentPath.push([x, y]), lineTo: (x, y) => this.currentPath.push([x, y]),
      closePath: () => this.polygons.push(this.currentPath), setLineDash() {},
      stroke() {}, arc() {}, fill() {},
      save() {}, restore() {},
      fillText: (text) => this.labels.push(text), strokeText() {},
      measureText: (text) => ({ width: text.length * 8 }),
    };
  }

  addEventListener(name, callback) {
    const previous = this.listeners.get(name);
    this.listeners.set(name, (...args) => { if (previous) previous(...args); return callback(...args); });
  }
  append(...children) {
    for (const child of children) {
      if (!child || typeof child !== 'object') continue;
      child.parentElement = this;
      this.children.push(child);
      this.registerTree(child);
    }
  }
  replaceChildren(...children) { this.children = []; this.append(...children); }
  registerTree(node) {
    if (node.id && this.registry) this.registry.set(node.id, node);
    for (const child of node.children || []) this.registerTree(child);
  }
  setAttribute(name, value) { this.attributes.set(name, String(value)); }
  set innerHTML(value) {
    this._innerHTML = String(value);
    this.children = [];
    for (const match of this._innerHTML.matchAll(/<(input|select|textarea|span|label)\b[^>]*\bid="([^"]+)"[^>]*>/g)) {
      const child = new Element(match[2], false, this.registry, match[1]);
      this.append(child);
    }
  }
  get innerHTML() { return this._innerHTML || ''; }
  getBoundingClientRect() { return this.rect; }
  getContext() { return this.context; }
  removeAttribute(name) { if (name === 'src') this.src = ''; }
  setPointerCapture() {}
  releasePointerCapture() {}
}

function rendererContext(picked) {
  const ids = [
    'cvNav', 'cvDbg', 'log', 'stageSel', 'stageInfo', 'stageDescription', 'vtkSettings', 'vtkControlsSummary', 'vtkPointSize', 'vtkPointSizeValue', 'pcd', 'mapName', 'start',
    'goal', 'via', 'inspect', 'roi', 'statusNav', 'pickMode', 'btnPick', 'btnRun',
    'btnBuild', 'btnNativeOutput', 'btnAuto', 'btnVtk', 'btnViaUndo', 'btnViaClear', 'btnSave', 'res',
    'voxel', 'veh', 'groundVoxel', 'groundInlier', 'groundClassify', 'noiseRadius', 'noiseNeighbors', 'supportRadius', 'obstacleGroundRadius', 'maxStep',
    'groundBackend', 'gridClusterTolerance', 'gridMinClusterPoints', 'csfResolution', 'csfThreshold', 'csfRigidness', 'csfIterations', 'csfSlopeSmoothing',
    'radius', 'margin', 'planner', 'reverse', 'smooth', 'vtkTop', 'vtkReset', 'btnNavFit', 'planHint', 'logPanel', 'waypointStatus', 'showCompletion',
    'settingsStatus', 'btnDefaults', 'mapSettings', 'backendSettings', 'backendSettingsSummary', 'backendResult', 'vehicleSettings', 'inspectSettings', 'tab-nav', 'tab-dbg', 'panel-nav', 'panel-dbg',
    'mapAlgorithm', 'pipelineSettings', 'performanceSettings', 'performanceValidation', 'pipelineRunStatus', 'pipelineProgress', 'pipelineValidation', 'side-waypoints-tab', 'side-pipeline-tab', 'side-performance-tab', 'side-waypoints', 'side-pipeline', 'side-performance',
  ];
  const elements = new Map(ids.map((id) => [id, new Element(id, id === 'cvNav' || id === 'cvDbg', null)]));
  elements.get('vtkControlsSummary').parentElement = new Element('vtkSettingsSummary');
  const html = fs.readFileSync(path.join(__dirname, 'index.html'), 'utf8');
  for (const match of html.matchAll(/<input\b[^>]*\bid="([^"]+)"[^>]*\bvalue="([^"]*)"/g)) {
    if (elements.has(match[1])) elements.get(match[1]).value = match[2];
  }
  for (const panel of ['nav', 'dbg']) elements.get(`tab-${panel}`).dataset.panel = panel;
  elements.get('tab-nav').classList.add('active');
  elements.get('panel-nav').classList.add('active');
  elements.get('planner').value = 'hybrid';
  elements.get('groundBackend').value = 'local';
  elements.get('stageSel').value = 'costmap';
  elements.get('smooth').checked = true;
  elements.get('showCompletion').checked = true;
  elements.get('csfSlopeSmoothing').checked = true;
  elements.get('gridClusterTolerance').value = '.15';
  elements.get('gridMinClusterPoints').value = '2';
  elements.get('csfResolution').value = '.5';
  elements.get('csfThreshold').value = '.12';
  elements.get('csfRigidness').value = '2';
  elements.get('csfIterations').value = '500';
  elements.get('obstacleGroundRadius').value = '3';
  elements.get('veh').value = '2,1,1.5,0.5';
  elements.get('margin').value = '0.2';
  elements.get('btnRun').textContent = '开始路径规划';
  elements.get('btnBuild').textContent = '构建代价地图';
  elements.get('btnNativeOutput').textContent = '查看原生算法输出';
  elements.get('stageSel').options = [
    'raw', 'voxel', 'filtered', 'rejected', 'patches', 'terrain', 'segmentation', 'relative',
    'ground', 'obstacles', 'ground_completion', 'costmap', 'top',
  ].map((value) => ({ value, disabled: false }));
  const regions = Array.from({ length: 8 }, (_, value) => {
    const input = new Element(`region-${value}`);
    input.checked = true;
    input.dataset.region = String(value);
    return input;
  });
  const overlays = [1, 2, 4, 8, 16, 32].map((value) => {
    const input = new Element(`overlay-${value}`);
    input.checked = [1, 2, 8, 16].includes(value);
    input.dataset.overlay = String(value);
    return input;
  });
  const document = {
    getElementById(id) { return elements.get(id); },
    querySelectorAll(selector) {
      if (selector === '.tab') return [elements.get('tab-nav'), elements.get('tab-dbg')];
      if (selector === '.panel') return [elements.get('panel-nav'), elements.get('panel-dbg')];
      if (selector === 'button') return [...elements.values()].filter((element) => element.id.startsWith('btn'));
      if (selector === 'button,input,select,textarea') return [...elements.values()];
      if (selector === '[data-region]') return regions;
      if (selector === '[data-overlay]') return overlays;
      if (selector === '[data-region],[data-overlay]') return [...regions, ...overlays];
      if (selector === '[data-side-panel]') return [elements.get('side-waypoints-tab'), elements.get('side-pipeline-tab'), elements.get('side-performance-tab')];
      if (selector === '.side-panel') return [elements.get('side-waypoints'), elements.get('side-pipeline'), elements.get('side-performance')];
      if (selector === '[data-pipeline-field]') return [...elements.values()].filter(element => element.dataset.pipelineField);
      return [];
    },
    querySelector(selector) {
      if (selector === '.tab.active') return this.querySelectorAll('.tab').find(el => el.classList.contains('active'));
      const match = /^\.tab\[data-panel="(nav|dbg)"\]$/.exec(selector);
      return match ? elements.get(`tab-${match[1]}`) : null;
    },
    createElement(tag) { return new Element('', tag === 'canvas', elements, tag); },
  };
  for (const [id, element] of elements) { element.registry = elements; if (id === 'panel-pipeline') element.hidden = true; }
  for (const [id, value] of [['side-waypoints-tab', 'waypoints'], ['side-pipeline-tab', 'pipeline'], ['side-performance-tab', 'performance']]) {
    elements.get(id).dataset.sidePanel = value;
  }
  elements.get('side-waypoints-tab').classList.add('active');
  elements.get('side-waypoints').hidden = false;
  elements.get('side-pipeline').hidden = true;
  elements.get('side-performance').hidden = true;
  const vtk = { commands: [], frames: [] };
  const logSubscribers = [];
  const window = {
    addEventListener() {},
    pcdnav: {
      async pickPcd() { return picked.value; },
      async runPipeline() { throw new Error('本回归测试不应启动流程'); },
      async vtkCommand(command) {
        vtk.commands.push(command);
        return { ok: true, sequence: vtk.commands.length };
      },
      onVtkFrame(callback) { vtk.frames.push(callback); },
      async saveMap() { return null; },
      onLog(callback) { logSubscribers.push(callback); },
    },
  };
  class ResizeObserver { constructor(callback) { this.callback = callback; } observe() {} }
  const timers = new Map();
  let timerId = 0;
  const context = vm.createContext({
    console, document, window, devicePixelRatio: 1, Uint8ClampedArray, ResizeObserver,
    setTimeout(callback) { timers.set(++timerId, callback); return timerId; },
    clearTimeout(id) { timers.delete(id); },
  });
  const flushTimers = () => {
    const callbacks = [...timers.values()]; timers.clear();
    return Promise.all(callbacks.map(callback => callback()));
  };
  return { context, elements, document, vtk, logSubscribers, flushTimers };
}

function loadRenderer(context) {
  const html = fs.readFileSync(path.join(__dirname, 'index.html'), 'utf8');
  for (const match of html.matchAll(/<script\b[^>]*\bsrc="([^"]+)"[^>]*><\/script>/g)) {
    const file = path.join(__dirname, match[1]);
    vm.runInContext(fs.readFileSync(file, 'utf8'), context, { filename: path.basename(file) });
    if (match[1] === 'models/app_model.js') {
      context.window.PcdNavMVC = context.PcdNavMVC;
    }
  }
  vm.runInContext(`
    const __mvc = window.pcdnavMVC;
    globalThis.__mapState = () => __mvc.controller.getState();
    globalThis.__setMapState = (value) => Object.assign(__mvc.model.state, {
      navView: value.navView, nativeView: value.nativeView || null, stages: value.stages, T: value.T,
    });
    globalThis.__requestVtk = (...args) => __mvc.controller.requestVtkView(...args);
    globalThis.requestVtkView = (...args) => __mvc.controller.requestVtkView(...args);
    globalThis.__updatePipelineStage = (record) => __mvc.view.updatePipelineStage(record);
    globalThis.__lowObstacleCellStatus = (index) => __mvc.view.lowObstacleCellStatus(index);
    globalThis.__lowObstaclePlanStatus = (result) => __mvc.view.lowObstaclePlanStatus(result);
    globalThis.__showWaypointChecks = (checks) => __mvc.controller.showWaypointChecks(checks, ['起点'], false);
    globalThis.settingsInitialized = window.pcdnavMVC.ready;
    globalThis.clearVtk = () => __mvc.view.clearVtkImage();
    globalThis.updateBackendResult = (...args) => __mvc.view.updateBackendResult(...args);
    globalThis.visibleRegion = (...args) => __mvc.view.visibleRegion(...args);
    globalThis.drawNav = (...args) => __mvc.view.drawNav(...args);
    globalThis.resizeAll = (...args) => __mvc.view.resizeAll(...args);
    globalThis.worldToPix = (...args) => __mvc.view.worldToPix(...args);
    globalThis.cssToWorldNav = (...args) => __mvc.view.cssToWorldNav(...args);
    globalThis.regionMask = (...args) => __mvc.view.regionMask(...args);
    globalThis.overlayMask = (...args) => __mvc.view.overlayMask(...args);
    for (const name of ['navView','nativeView','stages','T','running','mapNeedsRebuild',
      'routeCurrent','vtkVehicleCurrent','establishedInspect','waypointChecks','checkRoles']) {
      Object.defineProperty(globalThis, name, {
        configurable: true,
        get: () => __mvc.controller.getState()[name],
        set: (value) => { __mvc.model.state[name] = value; },
      });
    }
  `, context, { filename: 'test_mvc_compat.js' });
}

async function testRendererMapSwitch() {
  const picked = { value: 'D:\\maps\\new_map.pcd' };
  const { context, elements } = rendererContext(picked);
  loadRenderer(context);
  const oldMap = { meta: { rows: 1, cols: 1, resolution: 1, origin_x: 0, origin_y: 0 } };
  vm.runInContext('__setMapState({ navView: ' + JSON.stringify(oldMap) +
                  ', stages: { raw: { xs: [1], ys: [2], zs: [3] } }, T: { stale: true } });', context);
  for (const [id, value] of Object.entries({
    start: '1,2', goal: '3,4', via: '5,6', inspect: '7,8', roi: '0,0,9,9',
  })) {
    elements.get(id).value = value;
  }

  await elements.get('btnPick').onclick();
  const state = vm.runInContext('__mapState()', context);
  assert.strictEqual(state.navView, null, '选择新 PCD 后必须清空旧代价地图');
  assert.strictEqual(state.stages, null, '选择新 PCD 后必须清空旧调试阶段');
  assert.strictEqual(state.T, null, '选择新 PCD 后必须清空旧坐标变换');
  for (const id of ['start', 'goal', 'via', 'inspect', 'roi']) {
    assert.strictEqual(elements.get(id).value, '', `选择新 PCD 后必须清空 ${id}`);
  }
  assert.strictEqual(elements.get('pcd').value, picked.value, '必须写入新 PCD 路径');
  assert.strictEqual(elements.get('statusNav').textContent, '已选择地图，请生成代价地图',
                     '选择新 PCD 后必须提示重新生成');

  const beforeCancel = vm.runInContext('__mapState()', context);
  elements.get('start').value = '保留起点';
  picked.value = null;
  await elements.get('btnPick').onclick();
  const afterCancel = vm.runInContext('__mapState()', context);
  assert.strictEqual(afterCancel.navView, beforeCancel.navView, '取消选择不得改写地图状态');
  assert.strictEqual(elements.get('start').value, '保留起点', '取消选择不得清空输入');
}

async function testRendererEmbeddedVtk() {
  const { context, elements, vtk } = rendererContext({ value: null });
  const decodeResolvers = [];
  elements.get('cvDbg').decode = () => new Promise(resolve => decodeResolvers.push(resolve));
  loadRenderer(context);
  const mapState = {
    navView: {
      meta: { rows: 1, cols: 1, resolution: 1, origin_x: 0, origin_y: 0 },
      rows: 1, cols: 1, baseRegion: [0], inflated: [0], path: [],
    },
    stages: null,
    T: null,
  };
  vm.runInContext(`__setMapState(${JSON.stringify(mapState)});`, context);
  vm.runInContext('__requestVtk()', context);
  await new Promise((resolve) => setImmediate(resolve));
  assert.strictEqual(vtk.commands[0], 'view costmap 255 27 640 480 1',
                     '默认应请求代价地图、八类区域和默认覆盖层');
  assert.strictEqual(vtk.frames.length, 1, '必须订阅主进程 VTK 帧事件');
  vtk.frames[0]({ image: 'data:image/png;base64,initial', sequence: 1 });
  assert.strictEqual(elements.get('cvDbg').src, 'data:image/png;base64,initial',
                     '图像必须只接受主进程发布的对应 VTK 帧');
  vtk.frames[0]({ image: 'data:image/png;base64,event', sequence: 9 });
  assert.strictEqual(elements.get('cvDbg').src, 'data:image/png;base64,event',
                     '异步 VTK 帧必须更新同一个内嵌图像');
  vtk.frames[0]({ image: 'data:image/png;base64,old-session', sequence: 20, generation: 1 });
  vtk.frames[0]({ image: 'data:image/png;base64,new-session', sequence: 1, generation: 2, description: '新阶段完整说明\n第二行 <仅文本>' });
  assert.strictEqual(elements.get('cvDbg').src, 'data:image/png;base64,new-session',
    '新地图会话序号从1开始时必须接受新帧，不得保留旧地图');
  vtk.frames[0]({ image: 'data:image/png;base64,late-old', sequence: 21, generation: 1, description: '过期说明' });
  assert.strictEqual(elements.get('cvDbg').src, 'data:image/png;base64,new-session',
    '旧地图会话的晚到高序号帧不得覆盖新地图');
  vtk.frames[0]({ image: 'data:image/png;base64,late-new', sequence: 0, generation: 2 });
  assert.strictEqual(elements.get('cvDbg').src, 'data:image/png;base64,new-session',
    '同一会话仍须拒绝晚到的旧序号帧');
  assert.equal(elements.get('stageDescription').textContent, '新阶段完整说明\n第二行 <仅文本>', '迟到帧不得覆盖当前完整说明');
  vtk.frames[0]({ image: 'data:image/png;base64,new-session-frame-4', sequence: 4, generation: 2 });
  assert(elements.get('stageInfo').textContent.includes('VTK 帧 #4'), '同代后续帧应更新当前帧信息');
  for (const resolve of decodeResolvers.slice(0, 4)) resolve();
  await new Promise(resolve => setImmediate(resolve));
  assert(!elements.get('stageInfo').textContent.includes('首次图像解码'), '换帧后失效的旧解码不能锁定指标');
  decodeResolvers[4]();
  await new Promise(resolve => setImmediate(resolve));
  assert(elements.get('stageInfo').textContent.includes('首次图像解码'), '后续帧首次成功解码后应补记耗时');
  vtk.frames[0]({ image: 'data:image/png;base64,new-session-frame-5', sequence: 5, generation: 2 });
  assert(elements.get('stageInfo').textContent.includes('首次图像解码'), '同代自动更新帧应保留首次解码耗时');
  vtk.frames[0]({ image: 'data:image/png;base64,next-generation', sequence: 1, generation: 3 });
  assert(!elements.get('stageInfo').textContent.includes('首次图像解码'), '切换generation应清除上一代解码指标');
  vtk.frames[0]({ image: 'data:image/png;base64,current-generation', sequence: 2, generation: 4 });
  decodeResolvers[5]();
  await new Promise(resolve => setImmediate(resolve));
  assert(elements.get('stageInfo').textContent.includes('VTK 帧 #2') &&
    !elements.get('stageInfo').textContent.includes('首次图像解码'), '过时generation的异步回调不得覆盖当前帧信息');
  decodeResolvers[6]();
  await new Promise(resolve => setImmediate(resolve));
  assert(elements.get('stageInfo').textContent.includes('首次图像解码'), '当前generation成功解码后应显示耗时');
  const beforeMap = vm.runInContext('__mapState().navView', context);
  elements.get('vtkPointSize').value = '3';
  elements.get('vtkPointSize').oninput();
  await new Promise(resolve => setImmediate(resolve));
  assert(elements.get('stageInfo').textContent.includes('首次图像解码'), '首次图像解码时间只在图片解码完成后显示');
  assert(vtk.commands.at(-1).endsWith(' 3'), '点大小调节应将像素直径立即传入视图命令');
  assert.equal(elements.get('vtkPointSizeValue').textContent, '3 px');
  assert.strictEqual(vm.runInContext('__mapState().navView', context), beforeMap, '显示调节不得替换地图');
  assert.equal(vm.runInContext('__mapState().mapNeedsRebuild', context), false, '点大小不得触发重建');
  elements.get('stageSel').value = 'ground';
  elements.get('stageSel').onchange();
  await new Promise(resolve => setImmediate(resolve));
  assert(vtk.commands.at(-1).startsWith('view ground ') && vtk.commands.at(-1).endsWith(' 3'), '切阶段必须保留像素点径');
  vm.runInContext('clearVtk()', context);
  assert(!elements.get('stageDescription').textContent.includes('新阶段'), '地图清空后不得显示旧阶段说明');
  assert.equal(elements.get('stageInfo').textContent, '未加载', '地图清空后不得保留解码耗时');
}

async function testPipelineProgressAndReusePatch() {
  const { context, elements, vtk, logSubscribers, flushTimers } = rendererContext({ value: null });
  const calls = [];
  context.window.pcdnav.runPipeline = async options => {
    calls.push(options);
    logSubscribers.forEach(callback => callback('@@PIPELINE_STAGE {"stage":"plan","elapsed_ms":2,"skipped":false,"input_count":2,"input_kind":"waypoints","output_count":2,"output_kind":"waypoints","success":1}\n'));
    vtk.frames[0]({ image: 'data:image/png;base64,reused-route', sequence: 4, generation: 1 });
    return {
      ok: true, reusedMap: true, exportDir: 'C:\\Temp\\reuse', timings: { nativeTotalMs: 18, readExportMs: 3 },
      planResult: { success: true, message: '路径规划成功',
        points: [{ x: 0.2, y: 0.2 }, { x: 0.6, y: 0.6 }], checks: [],
        waypoints: [], failed_segment: -1 },
    };
  };
  loadRenderer(context);
  for (const id of ['pipeline-stage-preprocess', 'pipeline-stage-ground', 'pipeline-stage-costmap', 'pipeline-stage-refinement']) {
    assert.equal(elements.get(id).open, false, `${id}默认应折叠`);
  }
  assert.strictEqual(elements.get('processingThreads').parentElement.parentElement.parentElement,
    elements.get('pipeline-stage-performance'), '线程与规划预算应进入独立的性能设置侧栏');
  const performanceStage = elements.get('pipeline-stage-performance');
  assert.equal(performanceStage.children.length, 1, '非折叠性能组不应重复生成标题');
  assert.equal(performanceStage.children[0].tagName, 'div', '性能组应直接呈现字段而不生成动态标题');
  assert(!performanceStage.children[0].children.some(node => node.className === 'hint stage-description'),
    '性能组描述应由侧栏标题下的静态简短说明承载');
  assert.equal(elements.get('performanceValidation').textContent, '参数格式有效', '性能页有效状态应保持简短');
  elements.get('side-performance-tab').onclick();
  assert.equal(elements.get('side-performance').hidden, false, '性能设置侧栏应可独立打开');
  assert.equal(elements.get('side-pipeline').hidden, true, '打开性能设置时建图流程侧栏应收起');
  const backendPicker = elements.get('groundBackend');
  assert.strictEqual(backendPicker.parentElement.parentElement, elements.get('mapAlgorithm'),
    '建图算法选择器必须独立于隐藏的建图侧栏和折叠参数，放在顶部常驻区');
  assert.equal(backendPicker.children.length, 3, '必须保留三个已有建图算法');
  const groundStage = vm.runInContext(`__updatePipelineStage({stage:'ground',elapsed_ms:7,skipped:false,input_count:1000,input_kind:'points',output_count:650,output_kind:'points',ground_points:400,non_ground_points:250})`, context);
  assert.equal(groundStage, '地面分离', '短阶段ID应转换为中文状态');
  assert(elements.get('pipeline-progress-ground').textContent.includes('地面 400 点 · 非地面 250 点'),
    '地面阶段应展示分类数量');
  assert(elements.get('pipelineRunStatus').textContent.includes('处理中：地面分离'), '阶段状态应即时更新');
  assert.equal(vm.runInContext(`__updatePipelineStage({stage:'export',elapsed_ms:4,skipped:false})`, context),
    '导出与文件写入', '原生导出阶段应在耗时列表单独显示');
  for (const [field, section] of [['normalizeMaxCells', 'normalization'], ['ghostMaxDepth', 'ghost_removal'], ['completionMaxSpan', 'completion']]) {
    assert.strictEqual(elements.get(field).parentElement.parentElement, elements.get(`refinement-${section}`), '审核参数必须归入独立步骤');
  }
  vm.runInContext(`__updatePipelineStage({stage:'post_noise',elapsed_ms:9,skipped:false,input_count:100,input_kind:'points',output_count:97,output_kind:'points',rejected_points:3})`, context);
  assert(elements.get('pipeline-progress-post_noise').textContent.includes('剔除 3 点'), '二次去噪须显示剔除数量');
  vm.runInContext(`__updatePipelineStage({stage:'normalization',elapsed_ms:2,skipped:false,candidate_components:4,accepted_components:1,accepted_cells:2,accepted_points:3,rejected_height:2,rejected_support:1})`, context);
  assert(elements.get('pipeline-progress-normalization').textContent.includes('高度不符 2'), '审核失败原因必须可见');
  assert(elements.get('pipeline-progress-normalization').textContent.includes('无可靠同层支撑 1'), '不能将不同拒绝原因混为已处理');
  vm.runInContext(`__updatePipelineStage({stage:'plan',elapsed_ms:3,skipped:false,input_count:2,input_kind:'waypoints',output_count:5,output_kind:'waypoints',success:1})`, context);
  assert(elements.get('pipeline-progress-plan').textContent.includes('路径点'), '路径阶段数量应显示为路径点');

  const map = {
    rows: 2, cols: 2, baseRegion: [0, 0, 0, 0], inflated: [0, 0, 0, 0], path: [{ x: 0, y: 0 }],
    meta: { rows: 2, cols: 2, resolution: .2, origin_x: 0, origin_y: 0, path_count: 1, path_length: 0,
      vehicle_height: 1.5, headroom: .5, ground_z: [0, 0, 0, 0], cost: [0, 0, 0, 0] },
  };
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:['raw'],T:null}); navCamera={centerX:.2,centerY:.2,zoom:2};`, context);
  const before = vm.runInContext('__mapState().navView', context);
  const camera = vm.runInContext('navCamera', context);
  elements.get('pcd').value = 'D:\\maps\\reuse.pcd';
  elements.get('start').value = '.2,.2';
  elements.get('goal').value = '.6,.6';
  await elements.get('btnRun').onclick();
  await flushTimers();
  const after = vm.runInContext('__mapState().navView', context);
  assert.equal(calls.length, 1, '复用路线请求应只提交一次规划');
  assert.strictEqual(after, before, '轻量规划必须复用同一张地图对象');
  assert.strictEqual(after.baseRegion, before.baseRegion, '轻量规划必须保留静态图层数组');
  assert.strictEqual(vm.runInContext('navCamera', context), camera, '轻量规划必须保留地图视角');
  assert.equal(after.meta.path_count, 2, '轻量规划应只更新路径统计');
  assert.equal(after.path.length, 2, '轻量规划应写入新路径');
  assert.equal(vtk.commands.length, 0, '轻量规划不得重复请求全量VTK场景；路线帧由原生输出');
  assert.equal(elements.get('cvDbg').src, 'data:image/png;base64,reused-route', '复用规划期间仍须显示原生推送的路线帧');
  assert(elements.get('statusNav').textContent.includes('规划算法 2 ms'),
    '全量结果缺少耗时时应回退使用 plan 阶段事件耗时');
  assert(elements.get('statusNav').textContent.includes('总等待'), '结果应显示从点击开始的总等待时间');
  assert(elements.get('statusNav').textContent.includes('原生总耗时 18 ms'), '应显示实际原生过程总耗时');
  assert(elements.get('statusNav').textContent.includes('导出读取 3 ms'), '应单独显示导出文件读取耗时');
  assert(elements.get('statusNav').textContent.includes('本次二维绘制'), '应单独显示本次同步二维绘制耗时');
}

async function testMapDependencyInvalidation() {
  const { context, elements } = rendererContext({ value: null });
  loadRenderer(context);
  const map = {
    rows: 2, cols: 2, baseRegion: [0, 0, 0, 0], inflated: [0, 0, 0, 0], lethal: [0, 0, 0, 0], path: [{ x: 0, y: 0 }],
    meta: { rows: 2, cols: 2, resolution: .2, origin_x: 0, origin_y: 0, path_count: 1, vehicle_height: 1.5,
      headroom: .5, ground_z: [0, 0, 0, 0], ceiling_z: [null, null, null, null], cost: [0, 0, 0, 0] },
  };
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:null,T:null});`, context);
  const clearStale = () => vm.runInContext('mapNeedsRebuild=false', context);
  const originalMap = vm.runInContext('__mapState().navView', context);
  elements.get('processingThreads').value = '16';
  elements.get('processingThreads').listeners.get('input')();
  assert.strictEqual(vm.runInContext('__mapState().navView', context), originalMap, '线程修改应保留已有地图');
  assert.equal(vm.runInContext('mapNeedsRebuild', context), false, '线程修改不得使地图过期');
  assert.equal(originalMap.path.length, 1, '线程修改不得清理当前路线');
  elements.get('timeLimit').value = '12';
  elements.get('timeLimit').listeners.get('input')();
  assert.equal(vm.runInContext('mapNeedsRebuild', context), false, '规划预算修改不得使地图过期');
  assert.equal(originalMap.path.length, 0, '规划预算修改应清理旧路线并触发后续预检');
  elements.get('roi').value = '0,0,1,1';
  elements.get('roi').listeners.get('input')();
  assert(vm.runInContext('mapNeedsRebuild', context), 'ROI变化必须立即标记已建地图过期');
  clearStale();
  elements.get('inflate').checked = true;
  elements.get('inflate').listeners.get('change')();
  assert(vm.runInContext('mapNeedsRebuild', context), '启用障碍膨胀必须立即标记已建地图过期');
  elements.get('margin').value = '.35';
  elements.get('margin').listeners.get('input')();
  assert(vm.runInContext('mapNeedsRebuild', context), '膨胀开启时改安全余量必须标记地图过期');
  elements.get('veh').value = '2.4,1.2,1.5,.5';
  elements.get('veh').listeners.get('input')();
  assert(vm.runInContext('mapNeedsRebuild', context), '膨胀开启时改车体长宽必须标记地图过期');
}

async function testBudgetInputValidation() {
  const { context, elements, flushTimers } = rendererContext({ value: null });
  const checkCalls = [], runCalls = [];
  context.window.pcdnav.checkWaypoints = async options => {
    checkCalls.push(options);
    return { ok: true, checks: [] };
  };
  context.window.pcdnav.runPipeline = async options => {
    runCalls.push(options);
    return { ok: false, message: '测试不应提交无效预算' };
  };
  loadRenderer(context);
  const map = {
    rows: 2, cols: 2, region: [0, 0, 0, 0], baseRegion: [0, 0, 0, 0], inflated: [0, 0, 0, 0],
    lethal: [0, 0, 0, 0], path: [{ x: 0, y: 0 }, { x: 1, y: 1 }],
    meta: { rows: 2, cols: 2, resolution: 1, origin_x: 0, origin_y: 0, path_count: 2,
      path_length: 1.414, vehicle_height: 1.5, headroom: .5,
      ground_z: [0, 0, 0, 0], ceiling_z: [null, null, null, null], cost: [0, 0, 0, 0] },
  };
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:null,T:null});`, context);
  elements.get('pcd').value = 'D:\\maps\\budget-input.pcd';
  elements.get('start').value = '0,0';
  elements.get('goal').value = '1,1';
  const navView = context.window.pcdnavMVC.model.state.navView;
  const canvas = elements.get('cvNav');
  const restorePath = () => {
    navView.path = [{ x: 0, y: 0 }, { x: 1, y: 1 }];
    navView.meta.path_count = 2;
    context.window.pcdnavMVC.view.drawNav();
  };

  elements.get('timeLimit').value = '12';
  elements.get('timeLimit').listeners.get('input')();
  assert.equal(navView.path.length, 0, '有效预算修改仍须立即清除旧路线');
  assert.equal(context.window.pcdnavMVC.model.state.mapNeedsRebuild, false, '有效预算修改不得使地图过期');
  await flushTimers();
  assert.equal(checkCalls.length, 1, '有效预算修改仍须触发去抖预检');
  assert.equal(checkCalls[0].timeLimit, 12, '预检请求必须收集当前有效时间预算');

  for (const [id, value, label] of [
    ['timeLimit', '0', '单次搜索时间上限'],
    ['maxExpansions', '9', 'Hybrid A* 最大扩展数'],
  ]) {
    restorePath();
    if (id === 'maxExpansions') elements.get('timeLimit').value = '12';
    const previousPaintCount = canvas.rectangles.length;
    const previousCheckCount = checkCalls.length;
    elements.get('statusNav').textContent = '规划成功 | 旧路线';
    elements.get(id).value = value;
    assert.doesNotThrow(() => elements.get(id).listeners.get('input')(),
      `${label}越界时，真实 input 监听不能抛出未捕获异常`);
    assert.equal(navView.path.length, 0, `${label}越界后模型路线必须清除`);
    assert(canvas.rectangles.length > previousPaintCount, `${label}越界后画布必须重绘以擦除旧路线`);
    assert(elements.get('statusNav').textContent.includes(label), `${label}越界后状态必须说明参数错误`);
    assert.equal(elements.get(id).attributes.get('aria-invalid'), 'true', `${label}越界必须保留表单校验错误`);
    await flushTimers();
    assert.equal(checkCalls.length, previousCheckCount, `${label}越界时不得向原生桥发送预检`);
  }

  restorePath();
  const previousCheckCount = checkCalls.length;
  elements.get('timeLimit').value = '';
  elements.get('maxExpansions').value = '250000';
  assert.doesNotThrow(() => elements.get('timeLimit').listeners.get('input')(),
    '空预算中间态不能退化为按默认值预检');
  await flushTimers();
  assert.equal(checkCalls.length, previousCheckCount, '空预算中间态不得排队预检');
  assert.equal(navView.path.length, 0, '空预算输入仍须清除旧路线');
  assert(elements.get('statusNav').textContent.includes('单次搜索时间上限'), '空预算输入必须给出可理解的错误状态');

  await elements.get('btnRun').onclick();
  assert.equal(runCalls.length, 0, '运行入口不得把界面空预算静默替换为默认值后提交');
  assert(elements.get('statusNav').textContent.includes('单次搜索时间上限'), '拒绝无效预算后应显示明确失败原因');
  assert.equal(context.window.pcdnavMVC.model.state.running, false, '拒绝无效预算后任务状态必须复原');

  await flushTimers();
  elements.get('timeLimit').value = '12';
  elements.get('maxExpansions').value = '250000';
  elements.get('maxExpansions').listeners.get('input')();
  await flushTimers();
  assert.equal(checkCalls.length, previousCheckCount + 1, '预算恢复合法后应重新安排预检');
  assert.equal(checkCalls.at(-1).timeLimit, 12, '恢复后的预检应使用新时间预算');
  assert.equal(checkCalls.at(-1).maxExpansions, 250000, '恢复后的预检应使用新扩展预算');
  assert.equal(navView.path.length, 0, '预算恢复合法后仍须保持旧路线清除');
  assert.equal(context.window.pcdnavMVC.model.state.mapNeedsRebuild, false, '恢复合法预算不得使地图过期');
  assert(!elements.get('statusNav').textContent.includes('参数无效'), '预算恢复合法后错误状态应消失');
  assert.equal(elements.get('performanceValidation').dataset.state, 'ready', '预算恢复合法后性能表单应恢复有效状态');
}

async function testPipelineDependentControlsToggle() {
  const { context, elements } = rendererContext({ value: null });
  loadRenderer(context);
  const enabled = elements.get('noiseFilterEnabled');
  const radius = elements.get('noiseRadius');
  const neighbors = elements.get('noiseNeighbors');
  radius.value = '.7';
  neighbors.value = '7';
  enabled.checked = false;
  enabled.listeners.get('change')();
  assert(radius.disabled && neighbors.disabled, '关闭去噪后，其依赖参数应立即禁用');
  assert.equal(radius.value, '.7', '禁用去噪不应清除半径参数');
  assert.equal(neighbors.value, '7', '禁用去噪不应清除邻居数参数');
  enabled.checked = true;
  enabled.listeners.get('change')();
  assert(!radius.disabled && !neighbors.disabled, '重新启用去噪后，依赖参数应恢复可编辑');
  assert.equal(radius.value, '.7', '重新启用后应保留半径参数');
  assert.equal(neighbors.value, '7', '重新启用后应保留邻居数参数');
}

async function testRendererNativeOutput() {
  const { context, elements, vtk } = rendererContext({ value: null });
  const calls = [];
  context.window.pcdnav.runPipeline = async (options) => {
    calls.push(JSON.parse(JSON.stringify(options)));
    if (options.nativeOutput) return {
      ok: true, nativeOutput: true, exportDir: 'C:\\Temp\\native-grid',
      nativeMeta: {
        backend_id: 'grid_map', backend_label: 'grid_map 原生栅格聚类高程',
        backend_revision: 'cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4',
        backend_parameters: { cluster_tolerance: .3, cluster_min_points: 2 },
      },
      nativeStages: ['raw', 'terrain'],
    };
    return {
      ok: true, exportDir: 'C:\\Temp\\costmap', stages: {},
      payload: {
        meta: { rows: 1, cols: 1, resolution: 1, origin_x: 0, origin_y: 0,
          vehicle_height: 1.5, headroom: .5, backend_id: 'grid_map', backend_label: 'grid_map 高程' },
        rows: 1, cols: 1, baseRegion: [0], inflated: [0], path: [],
        result: { success: true, message: '代价地图构建完成，未请求路径规划', checks: [], failed_waypoint: -1, failed_segment: -1 },
      },
    };
  };
  loadRenderer(context);
  assert(elements.get('btnNativeOutput').disabled, 'local 后端不得启用原生算法输出');
  elements.get('groundBackend').value = 'grid_map';
  elements.get('groundBackend').listeners.get('change')();
  assert(!elements.get('btnNativeOutput').disabled, 'grid_map 后端必须启用原生算法输出');
  elements.get('pcd').value = 'D:\\maps\\native.pcd';
  elements.get('roi').value = '1,2,3,4';
  elements.get('start').value = '1,2';
  elements.get('goal').value = '3,4';
  await elements.get('btnNativeOutput').onclick();
  assert.deepStrictEqual(calls[0], {
    pcd: 'D:\\maps\\native.pcd', embeddedView: true, nativeOutput: true, groundBackend: 'grid_map',
  }, '原生输出只能传入协议要求的 PCD、后端和内嵌标记，不能混入项目参数、ROI 或规划点');
  const nativeState = vm.runInContext('__mapState()', context);
  assert.strictEqual(nativeState.navView, null, '原生输出不得保留车辆代价地图');
  assert.deepStrictEqual(JSON.parse(JSON.stringify(nativeState.nativeView.stages)), ['raw', 'terrain'],
    'grid_map 原生输出只能开放原始点云和原生高程阶段');
  assert(elements.get('stageSel').options.find((option) => option.value === 'costmap').disabled,
    '原生输出必须禁用代价地图阶段');
  assert(elements.get('btnRun').disabled && elements.get('btnAuto').disabled,
    '原生输出期间必须禁用路径规划与自动演示入口');
  assert(elements.get('planHint').textContent.includes('不含车辆代价地图'), '原生输出必须明确不能规划');
  assert(elements.get('backendResult').textContent.includes('原生算法输出') &&
    elements.get('backendResult').textContent.includes('点簇 0.3m'), '原生实际参数必须显示在结果摘要');
  assert(vtk.commands.some((command) => command.startsWith('view terrain ')), '原生输出必须默认展示内嵌 VTK 算法结果');
  await elements.get('btnBuild').onclick();
  const recovered = vm.runInContext('__mapState()', context);
  assert(recovered.navView && !recovered.nativeView, '回到定制建图后必须恢复车辆代价地图会话');
  assert(!elements.get('btnRun').disabled && !elements.get('btnAuto').disabled,
    '回到定制建图后必须恢复路径规划入口');
}

async function testVtkLateCommandAcrossReset() {
  for (const rejected of [false, true]) {
    const { context, elements } = rendererContext({ value: null });
    context.window.pcdnav.pickPcd = async () => 'D:\\maps\\replacement.pcd';
    loadRenderer(context);
    let resolve, reject;
    context.window.pcdnav.vtkCommand = () => new Promise((yes, no) => { resolve = yes; reject = no; });
    vm.runInContext('navView = {}; requestVtkView();', context);
    await elements.get('btnPick').onclick();
    elements.get('stageInfo').textContent = '新会话等待首帧';
    if (rejected) reject(new Error('旧会话已关闭'));
    else resolve({image:'data:image/png;base64,stale-command',sequence:99});
    await new Promise(done => setImmediate(done));
    assert.equal(elements.get('stageInfo').textContent, '新会话等待首帧', '旧请求的成功或失败不得覆盖重置后的会话');
    assert.notEqual(elements.get('cvDbg').src, 'data:image/png;base64,stale-command', '旧请求图像不得污染新会话');
    vm.runInContext('__setMapState({navView:null,nativeView:{meta:{backend_id:"csf"},stages:["raw"]},stages:null,T:null});', context);
    context.window.pcdnav.vtkCommand = async () => { throw new Error('当前会话真实故障'); };
    vm.runInContext('requestVtkView()', context);
    await new Promise(done => setImmediate(done));
    assert(elements.get('stageInfo').textContent.includes('当前会话真实故障'), '当前会话的错误必须正常显示');
  }
}

async function testVtkPausedDuringMapReplacement() {
  const { context, elements } = rendererContext({ value: null });
  loadRenderer(context);
  const oldMap = {
    rows: 1, cols: 1, baseRegion: [0], inflated: [0], path: [],
    meta: { rows: 1, cols: 1, resolution: .2, origin_x: 0, origin_y: 0,
      path_count: 0, path_length: 0, vehicle_height: 1.5, headroom: .5,
      ground_z: [0], ceiling_z: [null], cost: [0] },
  };
  vm.runInContext(`__setMapState({navView:${JSON.stringify(oldMap)},stages:null,T:null}); mapNeedsRebuild=true;`, context);
  elements.get('pcd').value = 'D:\\maps\\replacement.pcd';
  const commands = [];
  let rejectOldView, finishBuild;
  context.window.pcdnav.vtkCommand = command => {
    commands.push(command);
    if (commands.length === 1) return new Promise((resolve, reject) => { rejectOldView = reject; });
    return Promise.resolve({ image: 'data:image/png;base64,new-map', sequence: 1, generation: 2 });
  };
  context.window.pcdnav.runPipeline = () => new Promise(resolve => { finishBuild = resolve; });
  vm.runInContext('__requestVtk()', context);
  assert.equal(commands.length, 1, '建图前必须存在可失效的旧会话VTK请求');

  const build = elements.get('btnBuild').onclick();
  assert(vm.runInContext('__mapState().running', context), '构建期间必须标记任务运行中');
  vm.runInContext('__requestVtk()', context);
  elements.get('cvDbg').listeners.get('wheel')({ deltaY: 120, preventDefault() {} });
  assert.equal(commands.length, 1, '地图替换期间不能向旧VTK会话发送命令');
  assert(vm.runInContext('__mapState().vtkNeedView', context), '建图期间的视图刷新应等待新会话，而不是丢失');

  rejectOldView(new Error('没有可用会话'));
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(commands.length, 1, '旧请求结束后也不能在建图期间调度VTK命令');
  assert(!elements.get('log').textContent.includes('没有可用会话'), '旧会话晚到错误不得污染新地图状态');

  const newMap = {
    ...oldMap,
    meta: { ...oldMap.meta },
    result: { success: true, message: '代价地图构建完成', checks: [], failed_waypoint: -1, failed_segment: -1 },
  };
  finishBuild({ ok: true, exportDir: 'C:\\Temp\\replacement', stages: {}, payload: newMap });
  await build;
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(commands.length, 2, '建图结束后应只为新会话发送待处理的视图请求');
  assert(commands[1].startsWith('view costmap '), '恢复调度时应请求新地图代价网格视图');
  assert.equal(elements.get('cvDbg').src, 'data:image/png;base64,new-map', '新会话首帧应正常显示');
  assert(!elements.get('log').textContent.includes('内嵌 VTK 视图失败'), '新地图构建期间不得记录旧会话VTK故障');

  const failed = rendererContext({ value: null });
  loadRenderer(failed.context);
  vm.runInContext(`__setMapState({navView:${JSON.stringify(oldMap)},stages:null,T:null}); mapNeedsRebuild=true;`, failed.context);
  failed.elements.get('pcd').value = 'D:\\maps\\failed-replacement.pcd';
  let finishFailedBuild;
  failed.context.window.pcdnav.runPipeline = () => new Promise(resolve => { finishFailedBuild = resolve; });
  const failedBuild = failed.elements.get('btnBuild').onclick();
  vm.runInContext('__requestVtk()', failed.context);
  assert(vm.runInContext('__mapState().vtkNeedView', failed.context), '失败构建期间也要保留待完成的尺寸刷新状态');
  finishFailedBuild({ ok: false, message: '构建失败' });
  await failedBuild;
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(failed.vtk.commands.length, 0, '建图失败且旧会话可能已关闭时不得重发VTK视图请求');
  assert(!failed.elements.get('log').textContent.includes('内嵌 VTK 视图失败'), '建图失败不得因旧会话失效而追加VTK错误');
}

async function testManualMapPicking() {
  const { context, elements } = rendererContext({ value: null });
  context.devicePixelRatio = 1.25;
  const canvas = elements.get('cvNav');
  canvas.rect = { width: 641.3, height: 479.7, left: 17, top: 31 };
  loadRenderer(context);
  const count = 40 * 60;
  const map = {
    rows: 40, cols: 60, path: [], baseRegion: Array(count).fill(0),
    inflated: Array(count).fill(0), lethal: Array(count).fill(0),
    meta: { rows: 40, cols: 60, resolution: 0.2, origin_x: -3.1234567, origin_y: -2.2345678,
      ground_z: Array(count).fill(1.25), ceiling_z: Array(count).fill(null),
      cost: Array(count).fill(0), vehicle_height: 1.5 },
  };
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:null,T:null}); resizeAll();`, context);
  const click = (x, y, mode) => {
    if (mode) elements.get('pickMode').value = mode;
    const [px, py] = vm.runInContext(`worldToPix(${x},${y})`, context);
    canvas.listeners.get('click')({ clientX: canvas.rect.left + px * canvas.rect.width / canvas.width,
      clientY: canvas.rect.top + py * canvas.rect.height / canvas.height });
  };
  click(-0.12349999, 1.23456789, 'start');
  const point = elements.get('start').value.split(',').map(Number);
  assert(Math.abs(point[0] + 0.12349999) < 1e-10 && Math.abs(point[1] - 1.23456789) < 1e-10,
    '非整数DPI和CSS尺寸下，点击坐标必须完整保留，不能四舍五入跨格');
  assert.equal(elements.get('pickMode').value, 'goal', '选择起点后应切换到终点');
  assert(canvas.labels.some(text => text.includes('起点')), '点选后必须立即绘制起点标记');
  click(4, 3, 'goal');
  click(1, 2, 'via'); click(2, 2, 'via');
  assert.equal(elements.get('via').value.split('\n').length, 2, '中间点必须按点击顺序追加');
  elements.get('btnViaUndo').onclick();
  assert.equal(elements.get('via').value.split('\n').length, 1, '删除末点不得清空前面的点');
  elements.get('btnViaClear').onclick();
  assert.equal(elements.get('via').value, '', '清空中间点必须生效');
  const saved = elements.get('start').value;
  click(-100, -100, 'start');
  assert.equal(elements.get('start').value, saved, '地图外点击不得改写起点');
  const beforeZoom = vm.runInContext('cssToWorldNav(200,150)', context);
  canvas.listeners.get('wheel')({ clientX: 217, clientY: 181, deltaY: -240, preventDefault() {} });
  const afterZoom = vm.runInContext('cssToWorldNav(200,150)', context);
  assert(Math.hypot(beforeZoom[0] - afterZoom[0], beforeZoom[1] - afterZoom[1]) < 1e-9,
    '滚轮缩放必须保持鼠标下的地图位置');
  click(2.12345678, 1.87654321, 'goal');
  assert(Math.abs(Number(elements.get('goal').value.split(',')[0]) - 2.12345678) < 1e-10,
    '缩放后点选坐标必须一致');
  canvas.rect.width = 803.7; canvas.rect.height = 523.1;
  vm.runInContext('resizeAll()', context);
  click(2.12345678, 1.87654321, 'goal');
  assert(Math.abs(Number(elements.get('goal').value.split(',')[1]) - 1.87654321) < 1e-10,
    '窗口缩放后点选坐标必须一致');
  const oldStart = elements.get('start').value;
  const oldPosition = vm.runInContext('cssToWorldNav(200,150)', context);
  canvas.listeners.get('pointerdown')({ pointerId: 1, button: 0, shiftKey: true,
    clientX: 217, clientY: 181, preventDefault() {} });
  canvas.listeners.get('pointermove')({ pointerId: 1, clientX: 257, clientY: 201 });
  canvas.listeners.get('pointerup')({ pointerId: 1, type: 'pointerup' });
  click(1, 1, 'start');
  assert.equal(elements.get('start').value, oldStart, '平移结束产生的click不得设置路径点');
  const movedPosition = vm.runInContext('cssToWorldNav(200,150)', context);
  assert(Math.hypot(movedPosition[0] - oldPosition[0], movedPosition[1] - oldPosition[1]) > 0.1,
    '平移必须改变视图中的世界坐标');
  elements.get('btnNavFit').onclick();
  click(1.01234567, 2.12345678, 'start');
  assert(Math.abs(Number(elements.get('start').value.split(',')[0]) - 1.01234567) < 1e-10,
    '适配全图后点选仍须正确');
  let calls = 0;
  context.window.pcdnav.runPipeline = async () => { calls++; return {}; };
  elements.get('pcd').value = '真实地图.pcd';
  elements.get('start').value = '';
  await elements.get('btnRun').onclick();
  assert.equal(calls, 0, '手动规划缺少起点时不得隐式调用自动选点');
  elements.get('start').value = '0,1'; elements.get('goal').value = '';
  await elements.get('btnRun').onclick();
  assert.equal(calls, 0, '手动规划缺少终点时不得开始');
  elements.get('goal').value = '4,1';
  elements.get('goal').listeners.get('input')();
  assert(elements.get('statusNav').textContent.includes('起终点已设置'),
    '补全点位后不得继续显示缺少起终点的旧提示');
  let finish;
  context.window.pcdnav.runPipeline = () => new Promise(resolve => { finish = resolve; });
  const pending = elements.get('btnRun').onclick();
  assert.equal(elements.get('btnRun').textContent, '规划中…', '主操作必须明确显示正在规划');
  assert(elements.get('statusNav').textContent.includes('参数一致时复用已建地图'),
    '规划状态必须说明复用已建地图的条件');
  assert(vm.runInContext('__mapState().navView !== null', context), '规划期间必须保留地图');
  assert(elements.get('start').disabled && elements.get('pickMode').disabled && elements.get('via').disabled,
    '运行中必须锁定选点相关输入，防止界面点位与当前计算不一致');
  finish({}); await pending;
  assert.equal(elements.get('btnRun').textContent, '开始路径规划', '完成后恢复启动按钮');
  assert.equal(elements.get('logPanel').open, true, '执行失败必须展开错误日志');
  elements.get('log').scrollHeight = 500;
  elements.get('logPanel').listeners.get('toggle')();
  assert.equal(elements.get('log').scrollTop, 500, '展开日志必须能看到最新错误');
  assert(elements.get('planHint').textContent.includes('点击顶部'), '有起终点时应指引启动规划');
  assert(!elements.get('start').disabled && !elements.get('pickMode').disabled,
    '流程结束后必须恢复输入');
  elements.get('log').textContent = '';
  context.window.pcdnav.runPipeline = async () => ({ ok: true, payload: {
    ...map, meta: { ...map.meta, path_count: 0, path_length: 0 },
    result: { message: '吸附验证', waypoints: [{ x: 0.3, y: 1 }, { x: 4, y: 1 }] },
  } });
  await elements.get('btnRun').onclick();
  assert(elements.get('log').textContent.includes('起点吸附') &&
    elements.get('log').textContent.includes('0.300 m'), '规划吸附必须报告实际采用坐标及偏移');
  assert(!elements.get('log').textContent.includes('终点吸附'), '未吸附点无需报告偏移');
  assert.equal(elements.get('start').value, '0,1', '吸附提示不得修改用户请求点');
}

async function testMainPickHandler() {
  let choice = { canceled: true, filePaths: [] };
  let ready;
  let window;
  let resetKey = null;
  const navigation = {
    lastExport: '旧导出',
    resetMapSession(key) { resetKey = key; this.lastExport = null; },
    latestMapImage() { return this.lastExport; },
    closeSession() {}, closeActiveSession() {},
  };
  const handlers = new Map();
  const electron = {
    app: { whenReady: () => ({ then(callback) { ready = callback; } }), on() {} },
    BrowserWindow: class extends require('events').EventEmitter {
      constructor() {
        super();
        this.destroyed = false;
        this.webContents = Object.assign(new (require('events').EventEmitter)(), {
          id: 41, mainFrame: {}, isDestroyed: () => false, send() {},
        });
        window = this;
      }
      isDestroyed() { return this.destroyed; }
      loadFile() {}
    },
    ipcMain: { handle(name, callback) { handlers.set(name, callback); } },
    dialog: { async showOpenDialog() { return choice; } },
  };
  const requireStub = (name) => {
    if (name === 'electron') return electron;
    if (name === 'path') return path;
    if (name === 'fs') return fs;
    if (name === 'os') return require('os');
    if (name === 'child_process') return require('child_process');
    if (name === 'readline') return { createInterface() { return { on() {} }; } };
    if (name === './settings') return require('./settings');
    if (name === './services/pcd_navigation_service') return {
      PcdNavigationService: class { constructor() { return navigation; } },
    };
    if (name === './services/pipeline_data') return require('./services/pipeline_data');
    throw new Error(`不允许加载模块：${name}`);
  };
  const context = vm.createContext({ require: requireStub, process, console, __dirname });
  const source = fs.readFileSync(path.join(__dirname, 'main.js'), 'utf8');
  vm.runInContext(source, context, { filename: 'main.js' });
  ready();
  const pick = handlers.get('pick-pcd');
  assert.ok(pick, 'main.js 必须注册 pick-pcd 处理器');
  const event = { sender: window.webContents, senderFrame: window.webContents.mainFrame };

  assert.strictEqual(await pick(event), null, '取消选择必须返回 null');
  assert.strictEqual(navigation.latestMapImage(), '旧导出',
                     '取消选择不得使旧导出失效');

  choice = { canceled: false, filePaths: ['D:\\maps\\new_map.pcd'] };
  assert.strictEqual(await pick(event), 'D:\\maps\\new_map.pcd', '成功选择必须返回新路径');
  assert.strictEqual(navigation.latestMapImage(), null,
                     '成功选择新 PCD 必须使旧导出失效');
  assert.strictEqual(resetKey, '41', '新地图必须重置发起选择的窗口会话');
  assert.strictEqual(await pick({ sender: {}, senderFrame: {} }), null,
    '非主窗口选择请求必须在打开系统文件对话框前拒绝');
}

async function testWaypointPrecheck() {
  const { context, elements, flushTimers } = rendererContext({ value: null });
  loadRenderer(context);
  const map = {
    rows: 8, cols: 8, path: [{ x: 1, y: 1 }, { x: 6, y: 6 }], baseRegion: Array(64).fill(0),
    ceilingKnown: Array(64).fill(1), lethal: Array(64).fill(0),
    meta: { rows: 8, cols: 8, resolution: 1, origin_x: 0, origin_y: 0,
      ground_z: Array(64).fill(2), ceiling_z: Array(64).fill(null), cost: Array(64).fill(0),
      vehicle_height: 1.5, headroom: 0.5, path_count: 2, path_length: 7 },
    result: { success: true, message: '旧路线' },
  };
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:null,T:null}); resizeAll();`, context);
  elements.get('pcd').value = '真实地图.pcd';
  elements.get('start').value = '2,2';
  elements.get('goal').value = '5,5';
  let finishOld;
  context.window.pcdnav.checkWaypoints = () => new Promise(resolve => { finishOld = resolve; });
  elements.get('start').listeners.get('input')();
  const oldCheck = flushTimers();
  assert.equal(vm.runInContext('__mapState().navView.path.length', context), 0, '修改点位必须清除旧二维路径');
  assert.equal(vm.runInContext('__mapState().navView.meta.path_count', context), 0, '修改点位必须清除旧路径计数');
  assert.equal(vm.runInContext('overlayMask() & (8|16)', context), 0, '修改点位必须隐藏过期的三维路径与车体');
  elements.get('start').value = '2.1,2';
  elements.get('via').value = '4,4';
  const checks = [
    { requested: { x: 2.1, y: 2, yaw: Math.PI / 2, z: 2 }, accepted: { x: 2.6, y: 2.1, yaw: 0, z: 2 },
      valid: true, requested_valid: false, explicit_yaw: false, low_obstacle_required: true,
      reason: '偏好方向与低障冲突', blocked_cells: [[2, 2]] },
    { requested: { x: 4, y: 4, yaw: 0, z: 2 }, valid: false, requested_valid: false,
      explicit_yaw: false, reason: '2 米内无有效位姿', blocked_cells: [[4, 4]] },
    { requested: { x: 5, y: 5, yaw: 0, z: 2 }, accepted: { x: 5, y: 5, yaw: 0, z: 2 },
      valid: true, requested_valid: true, explicit_yaw: false, reason: '', blocked_cells: [] },
  ];
  let checkedOptions, checkCalls = 0;
  context.window.pcdnav.checkWaypoints = async options => {
    checkCalls++; checkedOptions = options; return { ok: true, checks };
  };
  elements.get('start').listeners.get('input')();
  elements.get('via').listeners.get('input')();
  const canvas = elements.get('cvNav');
  canvas.polygons = [];
  await flushTimers();
  assert.equal(checkCalls, 1, '连续输入必须去抖为一次原生整车预检');
  assert(elements.get('waypointStatus').textContent.includes('中间点 1 (4.000, 4.000)：未找到有效整车位姿'),
    '必须显示原生失败点的准确角色、坐标和原因');
  assert(elements.get('waypointStatus').textContent.includes('偏移 0.510 m'), '自动朝向候选必须显示真实位移');
  assert(elements.get('waypointStatus').textContent.includes('低障条件通行才可放置') &&
    elements.get('planHint').textContent.includes('先完整避开低障'), '低障候选必须明确显示为条件通行并优先避让');
  assert(canvas.paints.some(paint => paint.color === '#f5a336'), '低障条件候选应以橙色显示，不得误标成致命冲突红色');
  const corners = canvas.polygons[0].map(([x, y]) => vm.runInContext(`cssToWorldNav(${x},${y})`, context));
  assert(Math.abs(Math.max(...corners.map(p => p[0])) - Math.min(...corners.map(p => p[0])) - 1.4) < 1e-9 &&
    Math.abs(Math.max(...corners.map(p => p[1])) - Math.min(...corners.map(p => p[1])) - 2.4) < 1e-9,
    '足迹必须按原生朝向旋转并包含车辆长宽两侧安全余量');
  assert(canvas.rectangles.some(rect => Math.abs(rect[2] - vm.runInContext('T.scale', context)) < 1e-9),
    '原生冲突格必须画在地图上');
  finishOld({ ok: false, requiresRebuild: true, message: '过期的旧检查' });
  await oldCheck;
  assert(!elements.get('waypointStatus').textContent.includes('过期'), '迟到的旧点位结果不得覆盖新预检');
  assert.equal(vm.runInContext('mapNeedsRebuild', context), false, '过期预检不得把新地图错误标为失效');
  let runOptions;
  context.window.pcdnav.runPipeline = async options => {
    runOptions = options;
    return { ok: false, reusedMap: true, payload: { ...map, path: [],
      meta: { ...map.meta, path_count: 0, path_length: 0 },
      result: { message: '中间点无法放置整车', checks, failed_waypoint: 1, failed_segment: -1,
        low_obstacle_used: false, low_obstacle_relaxed: true, preference_message: '搜索预算耗尽' } } };
  };
  await elements.get('btnRun').onclick();
  assert.deepStrictEqual(JSON.parse(JSON.stringify(runOptions)), JSON.parse(JSON.stringify(checkedOptions)),
    '预检与真正规划必须使用完全相同的参数收集');
  assert(elements.get('statusNav').textContent.includes('复用已建地图'), '规划响应必须如实显示复用状态');
  assert(elements.get('log').textContent.includes('失败点：中间点 1'), '规划失败必须明确具体点位角色');
  assert(elements.get('statusNav').textContent.includes('低障优先避让与条件通行阶段均未找到路径'),
    '失败时必须显示低障优先阶段和条件通行阶段均未找到路线');
  assert(vm.runInContext('__mapState().navView !== null', context), '失败必须保留地图供调整');

  elements.get('pickMode').value = 'inspect';
  const [px, py] = vm.runInContext('worldToPix(1,1)', context);
  canvas.listeners.get('click')({ clientX: px, clientY: py });
  assert(elements.get('log').textContent.includes('顶部检查高度（含余量）4.000 m'),
    '顶部检查高度必须包含局部地面、固定车高与顶部余量');
  assert(elements.get('log').textContent.includes('开放，未检测到顶部实体'), 'ceilingKnown开放状态不可误报未知');
  assert(!elements.get('log').textContent.includes('规划阻挡：否'), '单格空闲不可误报为整车可通行');

  await elements.get('btnRun').onclick();
  elements.get('start').listeners.get('input')();
  assert.equal(vm.runInContext('overlayMask() & (8|16)', context), 16,
    '规划失败但已导出有效inspect时，修改路径点只隐藏旧路径，须保留独立检查车体');
  elements.get('inspect').value = '2,1';
  elements.get('inspect').listeners.get('input')();
  assert.equal(vm.runInContext('overlayMask() & 16', context), 0, '修改inspect自身必须隐藏旧检查车体');
  await elements.get('btnRun').onclick();

  context.window.pcdnav.checkWaypoints = async () => ({ ok: false, requiresRebuild: true, message: '建图参数不一致，请重建' });
  elements.get('res').value = '0.4';
  elements.get('res').listeners.get('input')();
  assert.equal(vm.runInContext('overlayMask() & 16', context), 0, '修改建图参数必须使独立检查车体失效');
  assert(elements.get('planHint').textContent.includes('旧地图'), '建图参数改变必须立即标明显示的是旧地图');
  await flushTimers();
  assert.equal(vm.runInContext('waypointChecks.length', context), 0, '参数不一致不得在旧地图显示预检结果');
  assert(elements.get('waypointStatus').textContent.includes('请重建'), '原生要求重建必须明确呈现');
  vm.runInContext('mapNeedsRebuild = false', context);
  elements.get('csfSlopeSmoothing').checked = false;
  elements.get('csfSlopeSmoothing').listeners.get('change')();
  assert.equal(vm.runInContext('mapNeedsRebuild', context), true, 'CSF 坡面后处理变化必须立即使地图失效');
}

async function testLowObstacleDiagnostics() {
  const { context, elements } = rendererContext({ value: null });
  loadRenderer(context);
  const map = {
    rows: 1, cols: 3, path: [], baseRegion: [0, 2, 2], region: [0, 2, 2],
    layerMask: [1, 4, 4], lethal: [0, 1, 1],
    nonLowCeilingKnown: [1, 0, 1],
    meta: { rows: 1, cols: 3, resolution: 1, origin_x: 0, origin_y: 0,
      ground_z: [0, 0, 0], ceiling_z: [null, 0.15, 0.15],
      non_low_ceiling_z: [null, null, null], cost: [0, 100, 100], vehicle_height: 1.5, headroom: 0.5 },
  };
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:null,T:null}); resizeAll();`, context);
  assert(vm.runInContext('__lowObstacleCellStatus(1)', context).includes('净空证据，保持阻挡'),
    '未知的排除低障净空必须保持阻挡，不能把null当作开放净空');
  assert(vm.runInContext('__lowObstacleCellStatus(2)', context).includes('观测净空满足单格车顶净空'),
    '排除低障后的已知开放净空应报告为可做条件通行检查');
  const previousLayers = map.layerMask[2];
  map.layerMask[2] |= 1 << 1;
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:null,T:null});`, context);
  assert(vm.runInContext('__lowObstacleCellStatus(2)', context).includes('仍按硬阻挡处理'),
    '低障与致命实体共存时不能放宽阻挡');
  map.layerMask[2] = previousLayers;
  delete map.layerMask;
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:null,T:null});`, context);
  assert(vm.runInContext('__lowObstacleCellStatus(2)', context).includes('缺少同格共存层证据'),
    '旧导出缺少分层掩码时必须保守处理');
  assert(vm.runInContext('__lowObstaclePlanStatus({success:true,points:[{}],low_obstacle_used:true,low_obstacle_relaxed:true})', context)
    .includes('本路线已条件通行低障'), '路线结果必须将实际低障通行标成条件状态');
  assert(vm.runInContext('__lowObstaclePlanStatus({success:true,points:[{}],low_obstacle_used:false,low_obstacle_relaxed:false})', context)
    .includes('未使用低障'), '普通路线应明确报告已优先避开低障');
  vm.runInContext('__showWaypointChecks([{requested:{x:.5,y:.5,yaw:0},accepted:{x:.5,y:.5,yaw:0},valid:true,requested_valid:false,low_obstacle_required:true,blocked_cells:[[0,1]]}])', context);
  assert(elements.get('waypointStatus').textContent.includes('低障条件通行才可放置'),
    '预检摘要必须透传低障条件字段');
}

async function testGroundCompletionEvidence() {
  const { context, elements, vtk } = rendererContext({ value: null });
  loadRenderer(context);
  const evidence = (index, kind, ceiling_z = null) => ({
    index, kind, source_cells: [0, 5], observed_point: kind === 1 ? [1.5, 0.5, 1.02] : null,
    max_prediction_error: 0.025, max_support_distance: 0.4, clearance_inferred: true,
    original_ground_z: null, original_ceiling_z: null, ground_z: 1, ceiling_z,
  });
  const map = {
    rows: 2, cols: 3, path: [], baseRegion: [0, 0, 0, 0, 5, 3],
    layerMask: [1, 1, 1, 1, 32, 9], lethal: [0, 0, 0, 0, 1, 0],
    completionKind: [0, 1, 2, 2, 0, 0], ceilingKnown: [1, 3, 3, 4, 0, 2],
    groundCompletions: [evidence(1, 1), evidence(2, 2), evidence(3, 2, 3.5)],
    meta: { rows: 2, cols: 3, resolution: 1, origin_x: 0, origin_y: 0,
      ground_z: [1, 1, 1, 1, null, 1], ceiling_z: [null, null, null, 3.5, null, 4],
      cost: [0, 0, 0, 0, 100, 15], vehicle_height: 1.5, headroom: 0.5 },
  };
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:null,T:null}); resizeAll();`, context);
  const canvas = elements.get('cvNav');
  const colors = () => canvas.paints.filter(p => p.color === '#39cbd5' || p.color === '#ffd75a');
  assert.equal(colors().length, 3, '默认必须标明真实点回收与无点补全格的位置');
  assert.equal(colors().filter(p => p.color === '#39cbd5').length, 1, '真实点回收使用青色');
  assert.equal(colors().filter(p => p.color === '#ffd75a').length, 2, '无点补全使用黄色');
  const before = JSON.stringify(vm.runInContext('__mapState().navView', context));
  canvas.paints = [];
  elements.get('showCompletion').checked = false;
  elements.get('showCompletion').listeners.get('change')();
  assert.equal(colors().length, 0, '关闭补全标记必须恢复原类别显示');
  assert.equal(JSON.stringify(vm.runInContext('__mapState().navView', context)), before,
    '补全标记显隐不得改写地面、净空、阻挡或路径');
  elements.get('showCompletion').checked = true;
  for (const layer of context.document.querySelectorAll('[data-region]')) layer.checked = false;
  canvas.paints = [];
  vm.runInContext('drawNav()', context);
  assert.equal(colors().length, 0, '关闭地图图层时不得泄露对应补全标记');
  for (const layer of context.document.querySelectorAll('[data-region]')) layer.checked = true;
  elements.get('pickMode').value = 'inspect';
  const inspect = index => {
    elements.get('log').textContent = '';
    const [x, y] = vm.runInContext(`worldToPix(${index % 3 + .5},${Math.floor(index / 3) + .5})`, context);
    canvas.listeners.get('click')({ clientX: x, clientY: y });
    return elements.get('log').textContent;
  };
  assert(inspect(0).includes('原有局部面支撑'), '原支撑地面与新增补全必须明确区分');
  const recovered = inspect(1);
  assert(recovered.includes('真实近地点回收') && recovered.includes('(1.500, 0.500, 1.020) m'),
    '真实点回收必须显示原始观测坐标');
  assert(recovered.includes('补全来源格（行,列）：(0,0)、(1,2)') && recovered.includes('0.025 m'),
    '点击补全格必须显示来源格与预测分歧证据');
  const inferred = inspect(2);
  assert(inferred.includes('无点孔洞补全') && inferred.includes('推断开放') && inferred.includes('非本格净空观测'),
    '无点补全的地面与开放净空都必须标明推断');
  assert(!inferred.includes('回收的真实近地点') && !inferred.includes('开放，未检测到顶部实体'),
    '无点补全不可冒充目标格真实点或观测开放净空');
  assert(inspect(3).includes('推断有限顶面 3.500 m（非本格净空观测）'),
    '推断有限顶面不能误称本格最近非地面观测点');
  assert(inspect(4).includes('无可靠地面支撑（未补全）'), '未补全未知格仍须保持未知语义');
  assert(inspect(5).includes('有限，最近非地面点 4.000 m'), '原有限顶部观测不得被改成推断');
  await new Promise(resolve => setImmediate(resolve));
  elements.get('stageSel').value = 'ground_completion';
  elements.get('stageSel').onchange();
  await new Promise(resolve => setImmediate(resolve));
  assert(vtk.commands.at(-1).startsWith('view ground_completion '), '补全阶段必须调用内嵌VTK的新证据阶段');
}

async function testSettingsPersistence() {
  const { context, elements, flushTimers } = rendererContext({ value: null });
  const htmlDefaults = { veh: elements.get('veh').value, radius: elements.get('radius').value };
  const clone = value => JSON.parse(JSON.stringify(value));
  const saved = [], flushCallbacks = [];
  let finishRead, failure = false, warning = '';
  const loaded = {
    values: { veh: '3,1.4,1.8,0.6', radius: '5', margin: '0', planner: 'grid', res: '0.4', voxel: '0',
      groundBackend: 'csf', csfResolution: '.4', csfThreshold: '.1', csfRigidness: '3', csfIterations: '600',
      noiseRadius: '.7', noiseNeighbors: '7', groundMinNormalZ: '.9', stageSel: 'terrain', vtkPointSize: '3', vtkPointScale: '4', start: '不应恢复的坐标' },
    checks: { reverse: true, smooth: false, showCompletion: false, noiseFilterEnabled: false, csfSlopeSmoothing: false },
    regionMask: 0, overlayMask: 27, panel: 'dbg', details: { 'pipeline-stage-preprocess': true, 'pipeline-stage-ground': false, vehicleSettings: true, logPanel: false, vtkSettings: true },
  };
  context.window.pcdnav.getSettings = () => new Promise(resolve => { finishRead = resolve; });
  context.window.pcdnav.saveSettings = async (snapshot, closeAfterSave) => {
    saved.push({ snapshot: clone(snapshot), closeAfterSave });
    return failure ? { ok: false, message: '配置目录无法写入' }
      : { ok: true, settings: snapshot, warning, path: '测试配置.json' };
  };
  context.window.pcdnav.onSettingsFlush = callback => flushCallbacks.push(callback);
  loadRenderer(context);
  assert(elements.get('btnPick').disabled && elements.get('veh').disabled, '读取配置完成前不得开放交互');
  const closingDuringRead = flushCallbacks[0]();
  assert.equal(saved.length, 0, '启动期间关闭必须等待读取，不能拿HTML默认值覆盖原配置');
  finishRead({ ok: true, settings: loaded, path: '测试配置.json' });
  await closingDuringRead;
  assert(!elements.get('btnPick').disabled && !elements.get('veh').disabled, '恢复完成后必须开放交互');
  assert.equal(saved.length, 1, '关闭刷新只需保存一次现场快照');
  assert.equal(saved[0].closeAfterSave, true, '关闭刷新必须使用保存后关闭语义');
  assert.equal(elements.get('veh').value, loaded.values.veh, '必须恢复车辆完整参数');
  assert.equal(elements.get('vtkPointSize').value, '3', '恢复点径像素设置');
  assert.equal(elements.get('vtkPointSizeValue').textContent, '3 px', '恢复值同步显示');
  assert.equal(elements.get('vtkSettings').open, true, '恢复VTK控制区展开状态');
  assert(elements.get('vtkControlsSummary').textContent.includes('点径 3 px'), '恢复后摘要同步点径');
  assert.equal(elements.get('margin').value, '0', '有效零值不能被默认安全余量覆盖');
  assert.equal(elements.get('smooth').checked, false, '关闭状态不能被HTML默认勾选覆盖');
  assert.equal(elements.get('groundBackend').value, 'csf', '必须恢复地面后端');
  assert.equal(elements.get('csfIterations').value, '600', '必须恢复当前后端参数');
  assert.equal(elements.get('csfSlopeSmoothing').checked, false, '必须恢复 CSF 坡面后处理开关');
  assert.equal(elements.get('csfResolution').disabled, false, '恢复CSF后，当前后端参数必须可编辑');
  assert.equal(elements.get('noiseRadius').disabled, true, '恢复关闭去噪状态后，其依赖参数必须禁用');
  assert.equal(elements.get('noiseNeighbors').disabled, true, '恢复关闭去噪状态后，邻居数必须禁用');
  assert.equal(elements.get('noiseRadius').value, '.7', '禁用状态仍须保留去噪半径配置');
  assert.equal(elements.get('noiseNeighbors').value, '7', '禁用状态仍须保留去噪邻居数配置');
  assert.equal(elements.get('groundMinNormalZ').value, '.9', '共用地面法向参数必须恢复');
  assert.equal(elements.get('groundMinNormalZ').disabled, false, '共用地面法向参数在CSF后端应可编辑');
  assert.equal(elements.get('groundMinNormalZ').parentElement.hidden, false, '共用地面法向参数在CSF后端应可见');
  assert(elements.get('csfResolution').parentElement.hidden === false &&
    elements.get('groundVoxel').parentElement.hidden,
    '恢复后只显示当前后端参数');
  vm.runInContext("updateBackendResult({backend_id:'grid_map',backend_label:'grid_map 高程',backend_revision:'cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4',backend_parameters:{cluster_tolerance:.15,min_cluster_points:2}})", context);
  assert(elements.get('backendResult').textContent.includes('grid_map 高程') &&
    elements.get('backendResult').textContent.includes('点簇 0.15m') &&
    elements.get('backendResult').textContent.includes('≥2点') &&
    !elements.get('backendResult').textContent.includes('CSF') &&
    elements.get('backendResult').title.includes('cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4'),
  '结果后端与参数必须读取导出元数据，不能使用当前下拉框或挤入完整版本号');
  assert.equal(vm.runInContext('regionMask()', context), 0, '全部图层关闭的零掩码必须恢复');
  assert(elements.get('tab-dbg').classList.contains('active') && elements.get('vehicleSettings').open &&
    elements.get('pipeline-stage-preprocess').open,
    '必须恢复当前页面与参数折叠状态');
  for (const id of ['pcd', 'roi', 'start', 'goal', 'via', 'inspect']) assert.equal(elements.get(id).value, '', `${id}不属于通用配置`);
  assert.equal(vm.runInContext('navView', context), null, '恢复配置不得恢复地图或启动原生计算');

  // 即使路径编辑临时屏蔽了覆盖层，也必须保存用户真实的勾选状态。
  vm.runInContext('routeCurrent = false; vtkVehicleCurrent = false;', context);
  elements.get('margin').value = '0.3';
  elements.get('margin').listeners.get('input')();
  await flushTimers();
  assert.equal(saved.at(-1).snapshot.overlayMask, 27, '不得保存临时屏蔽路径/车体后的派生掩码');
  assert(!Object.hasOwn(saved.at(-1).snapshot.values, 'roi') && !Object.hasOwn(saved.at(-1).snapshot.values, 'start'),
    '快照必须只包含通用配置白名单');
  elements.get('vtkTop').onclick();
  elements.get('tab-nav').onclick();
  elements.get('inspectSettings').open = true;
  elements.get('inspectSettings').listeners.get('toggle')();
  elements.get('vtkSettings').open = false;
  elements.get('vtkSettings').listeners.get('toggle')();
  await flushTimers();
  assert.equal(saved.at(-1).snapshot.values.stageSel, 'top', '顶视按钮直接赋值的阶段也须保存');
  assert.equal(saved.at(-1).snapshot.panel, 'nav', '页面切换必须保存');
  assert.equal(saved.at(-1).snapshot.details.vtkSettings, false, '收起VTK控制区触发自动保存');
  assert(saved.at(-1).snapshot.details.inspectSettings, '检查折叠面板状态必须保存');
  assert.equal(saved.at(-1).snapshot.values.groundBackend, 'csf', '后端必须进入配置白名单');
  assert.equal(saved.at(-1).snapshot.values.csfThreshold, '.1', '后端参数必须进入配置白名单');
  assert.equal(saved.at(-1).snapshot.checks.csfSlopeSmoothing, false, '后端开关必须进入配置白名单');

  elements.get('veh').value = '3.4,1.6,1.9,0.7';
  await flushCallbacks[0]();
  assert.equal(saved.at(-1).snapshot.values.veh, '3.4,1.6,1.9,0.7', '关闭快照必须包含未失焦且没有change事件的最新输入');
  const reopened = rendererContext({ value: null });
  reopened.context.window.pcdnav.getSettings = async () => ({ ok: true, settings: saved.at(-1).snapshot });
  reopened.context.window.pcdnav.saveSettings = async snapshot => ({ ok: true, settings: snapshot });
  loadRenderer(reopened.context);
  await vm.runInContext('settingsInitialized', reopened.context);
  assert.equal(reopened.elements.get('veh').value, elements.get('veh').value, '新窗口必须恢复前一个窗口实际保存的车辆参数');
  assert.equal(reopened.elements.get('vtkSettings').open, false, '新窗口恢复VTK收起状态');
  assert.equal(reopened.elements.get('vtkPointSize').value, '3', '点径像素必须跨窗口持久化');
  assert.equal(reopened.elements.get('stageSel').value, 'top', '新窗口必须恢复保存的显示设置');
  assert.equal(reopened.elements.get('groundBackend').value, 'csf', '新窗口必须恢复后端选择');

  const legacy = rendererContext({ value: null });
  legacy.context.window.pcdnav.getSettings = async () => ({ ok: true, settings: {
    values: { radius: '6', vtkPointScale: '4' }, checks: {},
  } });
  legacy.context.window.pcdnav.saveSettings = async snapshot => ({ ok: true, settings: snapshot });
  loadRenderer(legacy.context);
  await vm.runInContext('settingsInitialized', legacy.context);
  assert.equal(legacy.elements.get('vtkPointSize').value, '1', '旧倍率配置不得换算，必须保留1像素默认值');
  assert.equal(legacy.elements.get('vtkPointSizeValue').textContent, '1 px', '忽略旧倍率后标签须显示1像素');
  assert.equal(legacy.elements.get('vtkSettings').open, false, '缺少新字段的旧配置首次默认收起');
  assert.equal(legacy.elements.get('radius').value, '6', '忽略旧倍率时仍须恢复其他有效设置');

  failure = true;
  elements.get('radius').value = '6';
  elements.get('radius').listeners.get('input')();
  await flushTimers();
  assert(elements.get('settingsStatus').textContent.includes('配置保存失败') && elements.get('settingsStatus').dataset.state === 'error',
    '保存失败必须显示中文错误，不能显示成功');
  const attempts = saved.length;
  failure = false;
  elements.get('radius').listeners.get('input')();
  await flushTimers();
  assert.equal(saved.length, attempts + 1, '保存失败后相同配置再次输入必须能够重试');
  warning = '转弯半径无效，已保留上次有效值';
  elements.get('radius').value = '-1';
  elements.get('radius').listeners.get('input')();
  await flushTimers();
  assert(elements.get('settingsStatus').textContent.includes(warning) && elements.get('settingsStatus').dataset.state === 'warning',
    '服务端保留旧有效值的提示必须展示');
  warning = '';

  const map = { rows: 2, cols: 2, path: [{ x: 0, y: 0 }, { x: 1, y: 1 }], baseRegion: [0, 0, 0, 0],
    meta: { rows: 2, cols: 2, resolution: .2, origin_x: 0, origin_y: 0, vehicle_height: 1.5, headroom: .5 } };
  vm.runInContext(`__setMapState({navView:${JSON.stringify(map)},stages:null,T:null});`, context);
  const mapFields = { pcd: '保留地图.pcd', roi: '0,0,2,2', start: '0,0', goal: '1,1', via: '.5,.5', inspect: '.2,.2', pickMode: 'via' };
  for (const [id, value] of Object.entries(mapFields)) elements.get(id).value = value;
  await elements.get('btnDefaults').onclick();
  for (const [id, value] of Object.entries(mapFields)) assert.equal(elements.get(id).value, value, `恢复默认设置必须保留${id}`);
  assert.equal(elements.get('veh').value, htmlDefaults.veh, '默认车辆参数必须来自HTML初始值');
  assert.equal(elements.get('radius').value, htmlDefaults.radius, '默认转弯半径必须来自HTML初始值');
  assert(vm.runInContext('mapNeedsRebuild', context), '恢复不同的建图参数必须标明原地图需要重建');
  assert(vm.runInContext('navView !== null && navView.path.length === 0', context), '恢复规划相关默认值须清除旧路径且保留地图');
}

async function testSettingsReadFailure() {
  const { context, elements, flushTimers } = rendererContext({ value: null });
  let saves = 0, flush;
  context.window.pcdnav.getSettings = async () => { throw new Error('配置文件读取被拒绝'); };
  context.window.pcdnav.saveSettings = async () => { saves++; return { ok: true }; };
  context.window.pcdnav.onSettingsFlush = callback => { flush = callback; };
  loadRenderer(context);
  await vm.runInContext('settingsInitialized', context);
  assert(!elements.get('veh').disabled && !elements.get('btnPick').disabled, '读取失败仍应允许使用程序');
  assert(elements.get('settingsStatus').textContent.includes('配置读取失败'), '读取失败必须明确提示');
  elements.get('radius').value = '7';
  elements.get('radius').listeners.get('input')();
  await flushTimers();
  await flush();
  assert.equal(saves, 0, '读取失败时不能用当前默认表单覆盖未读原配置');
}

(async () => {
  const { context } = rendererContext({ value: null });
  loadRenderer(context);
  assert.strictEqual(vm.runInContext('visibleRegion((1<<1)|(1<<3),127)', context), 1,
    '同格致命与高空同时存在时默认显示致命');
  assert.strictEqual(vm.runInContext('visibleRegion((1<<1)|(1<<3),127&~(1<<1))', context), 3,
    '关闭致命后必须显示该格保留的高空层');
  assert.strictEqual(vm.runInContext('visibleRegion((1<<1)|(1<<3),0)', context), -1,
    '全部关闭时不得泄露隐藏层');
    assert.strictEqual(vm.runInContext('visibleRegion((1<<7)|(1<<3),255&~(1<<5))', context), 7,
      '关闭未确定空间不得隐藏已占据实体，待定高度优先高空');
    assert.strictEqual(vm.runInContext('visibleRegion((1<<7)|(1<<3),255&~(1<<7))', context), 3,
      '关闭待定高度占据后应显示同格高空');
  await testRendererMapSwitch();
  await testRendererEmbeddedVtk();
  await testPipelineProgressAndReusePatch();
  await testMapDependencyInvalidation();
  await testBudgetInputValidation();
  await testPipelineDependentControlsToggle();
  await testRendererNativeOutput();
  await testVtkLateCommandAcrossReset();
  await testVtkPausedDuringMapReplacement();
  await testManualMapPicking();
  await testWaypointPrecheck();
  await testLowObstacleDiagnostics();
  await testGroundCompletionEvidence();
  await testSettingsPersistence();
  await testSettingsReadFailure();
  await testMainPickHandler();
  console.log('地图切换状态回归通过');
})().catch((error) => {
  console.error(`地图切换状态回归失败：${error.stack || error.message}`);
  process.exitCode = 1;
});
