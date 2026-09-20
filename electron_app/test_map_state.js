'use strict';

const assert = require('assert');
const fs = require('fs');
const path = require('path');
const vm = require('vm');

class Element {
  constructor(id, canvas = false) {
    this.id = id;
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
    this.classList = { add() {}, remove() {} };
    this.dataset = {};
    this.selectedOptions = [{ text: '原始点云' }];
    this.width = canvas ? 640 : 0;
    this.height = canvas ? 480 : 0;
    this.context = {
      setTransform() {}, fillRect() {}, createImageData(width, height) {
        return { data: new Uint8ClampedArray(width * height * 4) };
      },
      putImageData() {}, drawImage() {}, beginPath() {}, moveTo() {}, lineTo() {},
      stroke() {}, arc() {}, fill() {},
    };
  }

  addEventListener(name, callback) { this.listeners.set(name, callback); }
  getBoundingClientRect() { return { width: 640, height: 480, left: 0, top: 0 }; }
  getContext() { return this.context; }
  removeAttribute(name) { if (name === 'src') this.src = ''; }
  setPointerCapture() {}
  releasePointerCapture() {}
}

function rendererContext(picked) {
  const ids = [
    'cvNav', 'cvDbg', 'log', 'stageSel', 'stageInfo', 'pcd', 'mapName', 'start',
    'goal', 'via', 'inspect', 'roi', 'statusNav', 'pickMode', 'btnPick', 'btnRun',
    'btnBuild', 'btnAuto', 'btnVtk', 'btnViaUndo', 'btnViaClear', 'btnSave', 'res',
    'voxel', 'veh', 'groundVoxel', 'groundInlier', 'groundClassify', 'noiseRadius', 'noiseNeighbors', 'supportRadius', 'obstacleGroundRadius', 'maxStep',
    'radius', 'margin', 'planner', 'reverse', 'smooth', 'vtkTop', 'vtkReset',
  ];
  const elements = new Map(ids.map((id) => [id, new Element(id, id === 'cvNav' || id === 'cvDbg')]));
  elements.get('stageSel').value = 'costmap';
  elements.get('smooth').checked = true;
  elements.get('obstacleGroundRadius').value = '3';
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
  const vtk = { commands: [], frames: [] };
  const document = {
    getElementById(id) { return elements.get(id); },
    querySelectorAll(selector) {
      if (selector === 'button') return [...elements.values()].filter((element) => element.id.startsWith('btn'));
      if (selector === '[data-region]') return regions;
      if (selector === '[data-overlay]') return overlays;
      if (selector === '[data-region],[data-overlay]') return [...regions, ...overlays];
      return [];
    },
    createElement(tag) { return new Element(tag, tag === 'canvas'); },
  };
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
      onLog() {},
    },
  };
  class ResizeObserver { constructor(callback) { this.callback = callback; } observe() {} }
  const context = vm.createContext({
    console, document, window, devicePixelRatio: 1, Uint8ClampedArray, ResizeObserver,
  });
  return { context, elements, vtk };
}

function loadRenderer(context) {
  const source = fs.readFileSync(path.join(__dirname, 'renderer.js'), 'utf8');
  vm.runInContext(`${source}\n;globalThis.__mapState = () => ({ navView, stages, T });\n` +
                  'globalThis.__setMapState = (value) => { navView = value.navView; stages = value.stages; T = value.T; };\n' +
                  'globalThis.__requestVtk = requestVtkView;',
                  context, { filename: 'renderer.js' });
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
  assert.strictEqual(vtk.commands[0], 'view costmap 255 27 640 480',
                     '默认应请求代价地图、八类区域和默认覆盖层');
  assert.strictEqual(vtk.frames.length, 1, '必须订阅主进程 VTK 帧事件');
  vtk.frames[0]({ image: 'data:image/png;base64,initial', sequence: 1 });
  assert.strictEqual(elements.get('cvDbg').src, 'data:image/png;base64,initial',
                     '图像必须只接受主进程发布的对应 VTK 帧');
  vtk.frames[0]({ image: 'data:image/png;base64,event', sequence: 9 });
  assert.strictEqual(elements.get('cvDbg').src, 'data:image/png;base64,event',
                     '异步 VTK 帧必须更新同一个内嵌图像');
}

async function testMainPickHandler() {
  let choice = { canceled: true, filePaths: [] };
  const handlers = new Map();
  const electron = {
    app: { whenReady: () => ({ then() {} }), on() {} },
    BrowserWindow: class {},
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
    throw new Error(`不允许加载模块：${name}`);
  };
  const context = vm.createContext({ require: requireStub, process, console, __dirname });
  const source = fs.readFileSync(path.join(__dirname, 'main.js'), 'utf8');
  vm.runInContext(`${source}\n;globalThis.__mainState = () => ({ lastExport });\n` +
                  'globalThis.__setLastExport = (value) => { lastExport = value; };',
                  context, { filename: 'main.js' });
  const pick = handlers.get('pick-pcd');
  assert.ok(pick, 'main.js 必须注册 pick-pcd 处理器');

  vm.runInContext('__setLastExport("旧导出")', context);
  assert.strictEqual(await pick(), null, '取消选择必须返回 null');
  assert.strictEqual(vm.runInContext('__mainState().lastExport', context), '旧导出',
                     '取消选择不得使旧导出失效');

  choice = { canceled: false, filePaths: ['D:\\maps\\new_map.pcd'] };
  assert.strictEqual(await pick(), 'D:\\maps\\new_map.pcd', '成功选择必须返回新路径');
  assert.strictEqual(vm.runInContext('__mainState().lastExport', context), null,
                     '成功选择新 PCD 必须使旧导出失效');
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
  await testMainPickHandler();
  console.log('地图切换状态回归通过');
})().catch((error) => {
  console.error(`地图切换状态回归失败：${error.stack || error.message}`);
  process.exitCode = 1;
});
