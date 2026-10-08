'use strict';

const assert = require('assert');
const { EventEmitter } = require('events');
const fs = require('fs');
const os = require('os');
const path = require('path');
const { PassThrough, Writable } = require('stream');
const vm = require('vm');
const { PcdNavigationService } = require('./services/pcd_navigation_service');
const { navigationArguments } = require('./services/pipeline_data');

const delay = (milliseconds) => new Promise((resolve) => setTimeout(resolve, milliseconds));

async function waitFor(predicate, message) {
  for (let attempt = 0; attempt < 100; ++attempt) {
    if (predicate()) return;
    await delay(5);
  }
  throw new Error(message);
}

function writeExport(exportDir, includeLayerMask, normalHigh = false) {
  fs.mkdirSync(exportDir, { recursive: true });
  fs.writeFileSync(path.join(exportDir, 'meta.json'), JSON.stringify({
    schema_version: 2, rows: 1, cols: 1, resolution: 1, origin_x: 0, origin_y: 0,
    ground_z: [0], ceiling_z: [null], cost: [0], path_count: 0, path_length: 0,
  }));
  fs.writeFileSync(path.join(exportDir, 'path.json'), JSON.stringify({ success: true, points: [] }));
  const legacyRegion = includeLayerMask ? 0 : 7;
  for (const name of ['region.raw', 'base_region.raw', 'lethal.raw', 'inflated.raw']) {
    fs.writeFileSync(path.join(exportDir, name), Buffer.from([legacyRegion]));
  }
  if (includeLayerMask) {
    fs.writeFileSync(path.join(exportDir, 'ceiling_known.raw'), Buffer.from([1]));
    fs.writeFileSync(path.join(exportDir, 'layer_mask.raw'), Buffer.from([normalHigh ? 0x08 : 0x20]));
    fs.writeFileSync(path.join(exportDir, 'unclassified.raw'), Buffer.from([normalHigh ? 0 : 1]));
    fs.writeFileSync(path.join(exportDir, 'occupied.raw'), Buffer.from([1]));
  }
  fs.writeFileSync(path.join(exportDir, 'costmap.png'), Buffer.from('地图'));
  fs.writeFileSync(path.join(exportDir, 'vtk_frame.png'), Buffer.from('初始帧'));
}

async function testCheckSupersededWhileWaitingForInitialFrame() {
  const service = new PcdNavigationService({ cliPath: 'mock' });
  let releaseInitialFrame;
  const commands = [];
  const viewer = {
    closed: false, ready: true, checkSequence: 0, navAck: null,
    commandTail: Promise.resolve(),
    initialFramePromise: new Promise(resolve => { releaseInitialFrame = resolve; }),
    child: { stdin: { write(command, callback) {
      commands.push(command.trim());
      const ack = viewer.navAck;
      viewer.navAck = null;
      clearTimeout(ack.timeout);
      process.nextTick(() => ack.resolve({ ok: true, checks: [] }));
      callback();
    } } },
  };
  service.activeViewer = viewer;
  const args = navigationArguments({ start: '0,0', vehicle: '2,1,1.5,.5' }, 'check');
  const outdated = service.queueNavigation(viewer, 'check', args);
  await Promise.resolve();
  const superseded = service.queueNavigation(viewer, 'check', args);
  const latest = service.queueNavigation(viewer, 'check', args);
  releaseInitialFrame();
  const [oldResult, middleResult, latestResult] = await Promise.all([outdated, superseded, latest]);
  assert(oldResult.superseded, '等待初始帧期间过期的预检必须丢弃');
  assert(middleResult.superseded, '只保留队列中最新的待执行预检');
  assert(latestResult.ok, '最新预检必须正常等待独占协议ACK');
  assert.equal(commands.length, 1, '等待首帧时只能发送最新预检');
  assert(commands[0].startsWith('check 1 '), '过期预检不能占用原生ACK编号');
}

async function testNavigationTimeoutCoversBudgetAndClosesViewer() {
  const service = new PcdNavigationService({ cliPath: 'mock' });
  const timers = [];
  const commands = [];
  const closedInput = [];
  const originalSetTimeout = global.setTimeout;
  const originalClearTimeout = global.clearTimeout;
  global.setTimeout = (callback, delay, ...args) => {
    const timer = { callback: () => callback(...args), delay, cleared: false,
      unref() { return this; } };
    timers.push(timer);
    return timer;
  };
  global.clearTimeout = (timer) => { if (timer) timer.cleared = true; };
  try {
    const viewer = {
      closed: false, ready: true, checkSequence: 0, navAck: null,
      initialFrameReady: true, initialFramePromise: Promise.resolve(),
      commandTail: Promise.resolve(), rejectInitialFrame() {},
      child: {
        killed: false, exitCode: null,
        stdin: {
          write(command, callback) { commands.push(command.trim()); callback?.(); },
          end(command) { closedInput.push(command); },
        },
        kill() { this.killed = true; },
      },
    };
    service.activeViewer = viewer;
    const args = navigationArguments({
      start: '0,0', via: ['4,0'], goal: '8,0', vehicle: '2,1,1.5,.5',
      planner: 'hybrid', timeLimit: 120, maxExpansions: 5000000,
    }, 'plan');
    const request = service.queueNavigation(viewer, 'plan', args);
    for (let attempt = 0; attempt < 5 && !viewer.navAck; ++attempt) await Promise.resolve();
    assert(viewer.navAck, '规划请求必须进入独占ACK等待');
    assert.equal(commands.length, 1, '必须只发送一条规划命令');
    assert.equal(commands[0].split(' ')[9], '3', '三点请求必须按原协议发送');
    const requestTimer = timers.find((timer) => timer === viewer.navAck.timeout);
    assert(requestTimer, '规划请求必须注册IPC等待超时');
    assert(requestTimer.delay >= 960000,
      '120秒×两路段×Hybrid和栅格回退×低障重试的IPC等待必须达到960秒以上');

    requestTimer.callback();
    await assert.rejects(request, /超时/, '真实触发IPC超时后必须拒绝规划请求');
    assert(viewer.closed, 'IPC超时后必须关闭失效地图viewer');
    assert.equal(service.activeViewer, null, 'IPC超时后不得继续暴露失效viewer');
    assert.equal(viewer.navAck, null, 'IPC超时后必须清理独占ACK');
    assert(requestTimer.cleared, '超时拒绝时必须清理当前ACK定时器');
    assert.deepStrictEqual(closedInput, ['close\n'], 'IPC超时后必须通知原生会话关闭');
    assert(timers.some((timer) => timer !== requestTimer && timer.delay === 1000),
      '关闭失效viewer后必须安排原生进程清理');
  } finally {
    global.setTimeout = originalSetTimeout;
    global.clearTimeout = originalClearTimeout;
  }
}

function makeServiceVtkViewer(service, exportDir, vtkCommandsVersion, commands, closeCommands = []) {
  const viewer = {
    closed: false, ready: true, initialFrameReady: true, initialFramePromise: Promise.resolve(),
    commandTail: Promise.resolve(), payloadReady: true, readingFrame: false,
    pendingFrameSequence: null, pendingFrameCommandId: null, lastSeenSequence: 0,
    lastDeliveredSequence: 0, frameAck: null, navAck: null, checkSequence: 0,
    vtkCommandsVersion, vtkCommandSequence: 0, generation: 1, exportDir,
    onFrame() {}, onLog() {},
    child: {
      killed: false, exitCode: null,
      stdin: {
        write(command, callback) { commands.push(command.trim()); callback?.(); },
        end(command) { closeCommands.push(command); },
      },
      kill() { this.killed = true; },
    },
  };
  service.activeViewer = viewer;
  return viewer;
}

async function testVtkCommandAckCorrelationAndLegacyTimeout() {
  const exportDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-vtk-ack-'));
  const timers = [];
  const commands = [];
  const legacyCommands = [];
  const closeCommands = [];
  const originalSetTimeout = global.setTimeout;
  const originalClearTimeout = global.clearTimeout;
  global.setTimeout = (callback, milliseconds, ...args) => {
    const timer = {
      milliseconds,
      callback: () => callback(...args),
      cleared: false,
      unref() { return this; },
    };
    timers.push(timer);
    return timer;
  };
  global.clearTimeout = (timer) => { if (timer) timer.cleared = true; };

  try {
    const service = new PcdNavigationService({ cliPath: 'mock' });
    const viewer = makeServiceVtkViewer(service, exportDir, 1, commands);
    const first = service.queueVtkCommand(viewer, 'view terrain 255 0 640 480');
    first.catch(() => {});
    for (let attempt = 0; attempt < 8 && !viewer.frameAck; attempt += 1) await Promise.resolve();
    assert.equal(commands[0], 'vtk 1 view terrain 255 0 640 480', '新协议必须给视图命令加编号');
    viewer.frameAck.timeout.callback();
    await assert.rejects(first, /超时/, '第一条新协议命令超时必须结束自己的等待');

    const second = service.queueVtkCommand(viewer, 'reset');
    second.catch(() => {});
    for (let attempt = 0; attempt < 8 && viewer.frameAck?.commandId !== 2; attempt += 1) await Promise.resolve();
    assert.equal(viewer.frameAck.commandId, 2, '超时后新协议viewer仍可发送下一条命令');

    fs.writeFileSync(path.join(exportDir, 'vtk_frame.png'), Buffer.from('命令1迟到帧'));
    fs.writeFileSync(path.join(exportDir, 'vtk_stage.txt'), '命令1');
    service.queueFrame(viewer, 1, 1);
    await new Promise((resolve) => originalSetTimeout(resolve, 20));
    assert.equal(viewer.frameAck.commandId, 2, '命令1成功迟到帧不得确认命令2');

    fs.writeFileSync(path.join(exportDir, 'vtk_frame.png'), Buffer.from('命令2匹配帧'));
    fs.writeFileSync(path.join(exportDir, 'vtk_stage.txt'), '命令2');
    service.queueFrame(viewer, 2, 2);
    const secondResult = await Promise.race([
      second,
      new Promise((resolve) => originalSetTimeout(() => resolve(null), 500)),
    ]);
    assert(secondResult, '命令2必须由自己的帧ACK完成');
    assert.equal(secondResult.sequence, 2);

    const third = service.queueVtkCommand(viewer, 'wheel 1');
    third.catch(() => {});
    for (let attempt = 0; attempt < 8 && viewer.frameAck?.commandId !== 3; attempt += 1) await Promise.resolve();
    viewer.frameAck.timeout.callback();
    await assert.rejects(third, /超时/);
    const fourth = service.queueVtkCommand(viewer, 'focus 1 2 10');
    fourth.catch(() => {});
    for (let attempt = 0; attempt < 8 && viewer.frameAck?.commandId !== 4; attempt += 1) await Promise.resolve();
    assert.equal(viewer.frameAck.commandId, 4);
    service.rejectFrameAck(viewer, '命令3迟到错误', 3);
    assert.equal(viewer.frameAck.commandId, 4, '命令3迟到错误不得拒绝命令4');

    fs.unlinkSync(path.join(exportDir, 'vtk_frame.png'));
    service.queueFrame(viewer, 3, 3);
    await new Promise((resolve) => originalSetTimeout(resolve, 20));
    assert.equal(viewer.frameAck.commandId, 4,
      '命令3迟到帧读取失败不得拒绝命令4');
    fs.writeFileSync(path.join(exportDir, 'vtk_frame.png'), Buffer.from('命令4匹配帧'));
    service.queueFrame(viewer, 4, 4);
    const fourthResult = await Promise.race([
      fourth,
      new Promise((resolve) => originalSetTimeout(() => resolve(null), 500)),
    ]);
    assert(fourthResult, '命令4必须由自己的帧ACK完成');
    assert.equal(fourthResult.sequence, 4);

    const legacyService = new PcdNavigationService({ cliPath: 'mock' });
    const legacyViewer = makeServiceVtkViewer(legacyService, exportDir, 0, legacyCommands);
    const legacyRequest = legacyService.queueVtkCommand(legacyViewer, 'reset');
    for (let attempt = 0; attempt < 8 && !legacyViewer.frameAck; attempt += 1) await Promise.resolve();
    assert.deepStrictEqual(legacyCommands, ['reset'], '旧CLI仍接收原始VTK命令');
    fs.writeFileSync(path.join(exportDir, 'vtk_frame.png'), Buffer.from('旧CLI正常帧'));
    legacyService.queueFrame(legacyViewer, 1);
    const legacyResult = await Promise.race([
      legacyRequest,
      new Promise((resolve) => originalSetTimeout(() => resolve(null), 500)),
    ]);
    assert(legacyResult && legacyResult.sequence === 1, '旧CLI原始帧响应仍能正常确认');

    const oldTimeoutService = new PcdNavigationService({ cliPath: 'mock' });
    const oldTimeoutViewer = makeServiceVtkViewer(
      oldTimeoutService, exportDir, 0, legacyCommands, closeCommands,
    );
    const oldRequest = oldTimeoutService.queueVtkCommand(oldTimeoutViewer, 'view terrain 255 0 640 480');
    oldRequest.catch(() => {});
    for (let attempt = 0; attempt < 8 && !oldTimeoutViewer.frameAck; attempt += 1) await Promise.resolve();
    oldTimeoutViewer.frameAck.timeout.callback();
    await assert.rejects(oldRequest, /超时/, '旧CLI帧ACK超时必须明确失败');
    assert(oldTimeoutViewer.closed && oldTimeoutService.activeViewer === null,
      '旧CLI帧ACK超时后必须作废viewer，避免迟到帧被后续请求复用');
    const afterTimeout = oldTimeoutService.queueVtkCommand(oldTimeoutViewer, 'reset');
    await assert.rejects(afterTimeout, /没有可用/, '旧CLI失效viewer不得继续接收VTK命令');
    assert.deepStrictEqual(closeCommands, ['close\n'], '旧CLI超时必须请求关闭原生会话');
  } finally {
    global.setTimeout = originalSetTimeout;
    global.clearTimeout = originalClearTimeout;
    for (const filename of ['vtk_frame.png', 'vtk_stage.txt']) {
      const file = path.join(exportDir, filename);
      if (fs.existsSync(file)) fs.unlinkSync(file);
    }
    fs.rmdirSync(exportDir);
  }
}

function writeNativeExport(exportDir, backend) {
  fs.mkdirSync(exportDir, { recursive: true });
  const stages = backend === 'grid_map' ? ['raw', 'terrain'] : ['raw', 'terrain', 'segmentation', 'ground', 'obstacles'];
  const parameters = backend === 'grid_map'
    ? { source: 'grid_map_pcl 官方 YAML 默认值', cluster_tolerance: .3, cluster_min_points: 2 }
    : { source: 'CSF C++ 构造函数默认值', cloth_resolution: .5, class_threshold: .5,
      rigidness: 3, iterations: 500, slope_smoothing: false };
  fs.writeFileSync(path.join(exportDir, 'native_meta.json'), JSON.stringify({
    schema_version: 1, mode: 'native_output', backend_id: backend,
    backend_label: backend === 'grid_map' ? 'grid_map 原生栅格聚类高程' : 'CSF 原生布料模拟',
    backend_revision: backend === 'grid_map'
      ? 'cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4'
      : 'd5952dade8011136a40544d78d970c8c959a10ba',
    stages, parameters,
  }));
  fs.writeFileSync(path.join(exportDir, 'vtk_frame.png'), Buffer.from('原生初始帧'));
}

class MockChild extends EventEmitter {
  constructor(exportDir, stageDescription) {
    super();
    this.exportDir = exportDir;
    this.stageDescription = stageDescription;
    this.stdout = new PassThrough();
    this.stderr = new PassThrough();
    this.killed = false;
    this.exitCode = null;
    this.commands = [];
    this.wireCommands = [];
    this.nextSequence = 2;
    this.stdin = new Writable({
      write: (chunk, _encoding, callback) => {
        const wireCommand = String(chunk).trim();
        this.wireCommands.push(wireCommand);
        const parts = wireCommand.split(' ');
        const commandId = parts[0] === 'vtk' ? Number(parts[1]) : null;
        const command = commandId === null ? wireCommand : parts.slice(2).join(' ');
        this.commands.push(command);
        if (command === 'close') process.nextTick(() => this.close(0));
        if (command.startsWith('view ') || command.startsWith('focus ') || command === 'reset') {
          this.frame(this.nextSequence++, commandId);
        }
        if (/^(check|plan) /.test(command)) {
          const parts = command.split(' ');
          const checks = Array.from({ length: Number(parts[9]) }, (_, index) => {
            const offset = 10 + index * 3;
            const requested = { x: Number(parts[offset]), y: Number(parts[offset + 1]),
              yaw: parts[offset + 2] === 'auto' ? 0 : Number(parts[offset + 2]), z: 0 };
            return { requested, accepted: requested, valid: true, requested_valid: true,
              explicit_yaw: parts[offset + 2] !== 'auto', reason: '车辆位姿有效', blocked_cells: [] };
          });
          const result = parts[0] === 'check' ? { ok: true, checks } : {
            ok: true, success: !this.planFails, fallback: false, message: this.planFails ? '测试路线无可用路径' : '测试规划成功',
            checks, failed_waypoint: -1, failed_segment: this.planFails ? 0 : -1,
            waypoints: checks.map((check) => check.accepted),
            points: this.planFails ? [] : checks.map((check) => check.accepted), elapsed_ms: 3,
          };
          const sendResult = () => this.stdout.write(`@@NAV_RESULT ${parts[1]} ${JSON.stringify(result)}\n`);
          if (this.holdNavigation) {
            this.pendingNavigationResult = sendResult;
          } else if (parts[0] === 'plan') {
            const sequence = this.nextSequence++;
            process.nextTick(() => {
              sendResult();
              setTimeout(() => this.frame(sequence), this.planFrameDelayMs || 0);
            });
          } else process.nextTick(sendResult);
        }
        callback();
      },
    });
  }

  frame(sequence, commandId = null) {
    fs.writeFileSync(path.join(this.exportDir, 'vtk_frame.png'), Buffer.from(`帧${sequence}`));
    if (this.stageDescription !== undefined) {
      fs.writeFileSync(path.join(this.exportDir, 'vtk_stage.txt'), this.stageDescription, 'utf8');
    }
    this.stdout.write(`@@VTK_FRAME ${sequence}${commandId === null ? '' : ` ${commandId}`}\n`);
  }

  releaseNavigation() {
    const sendResult = this.pendingNavigationResult;
    this.pendingNavigationResult = null;
    if (sendResult) process.nextTick(sendResult);
  }

  close(code) {
    if (this.exitCode !== null) return;
    this.exitCode = code;
    this.stdout.end();
    this.stderr.end();
    this.emit('close', code);
  }

  kill() {
    this.killed = true;
    this.close(1);
  }
}

function makeHarness(missingInitialFrame = false, includeLayerMask = true, normalHigh = false,
                     environment = process.env, exitBeforeReady = null, configuration = {}) {
  const handlers = new Map();
  const children = [];
  const lifecycle = new Map();
  const windows = [];
  let ready;
  class MockWindow extends EventEmitter {
    constructor() {
      super();
      this.destroyed = false;
      this.webContents = Object.assign(new EventEmitter(), sender(), { mainFrame: {} });
      windows.push(this);
    }
    loadFile() { this.webContents.emit('did-start-loading'); }
    isDestroyed() { return this.destroyed; }
    close() {
      const event = { prevented: false, preventDefault() { this.prevented = true; } };
      this.emit('close', event);
      if (event.prevented) return;
      this.destroyed = true;
      this.emit('closed');
      lifecycle.get('window-all-closed')?.();
    }
  }

  const electron = {
    app: {
      whenReady: () => ({ then(callback) { ready = callback; } }),
      on(name, callback) { lifecycle.set(name, callback); },
      getPath(name) {
        assert.equal(name, 'userData');
        assert(configuration.userData, '配置测试必须显式使用隔离userData');
        return configuration.userData;
      },
      quit() {
        lifecycle.get('before-quit')?.();
        windows.filter(window => !window.isDestroyed()).forEach(window => window.close());
        if (windows.every(window => window.isDestroyed())) lifecycle.get('will-quit')?.();
      },
    },
    BrowserWindow: MockWindow,
    ipcMain: { handle(name, callback) { handlers.set(name, callback); } },
    dialog: {},
  };
  const spawn = (_executable, argv, options) => {
    const exportDir = argv[argv.indexOf('--export-dir') + 1];
    const nativeOutput = argv.includes('--native-output');
    const backend = argv[argv.indexOf('--ground-backend') + 1];
    if (nativeOutput) writeNativeExport(exportDir, backend);
    else writeExport(exportDir, includeLayerMask, normalHigh);
    if (configuration.stageDescription !== undefined) {
      fs.writeFileSync(path.join(exportDir, 'vtk_stage.txt'), configuration.stageDescription, 'utf8');
    }
    if (missingInitialFrame) fs.rmSync(path.join(exportDir, 'vtk_frame.png'));
    const child = new MockChild(exportDir, configuration.stageDescription);
    child.argv = argv;
    child.env = options.env;
    children.push(child);
    process.nextTick(() => {
      if (exitBeforeReady !== null) { child.close(exitBeforeReady); return; }
      const commandCapability = configuration.vtkCommands === false ? '' : '@@VTK_COMMANDS 1\n';
      child.stdout.write(nativeOutput
        ? `原生构建耗时 37 ms\n原生准备完成\n@@VTK_FRAME 0\n@@NATIVE_READY\n@@VTK_READY\n${commandCapability}@@VTK_FRAME 1\n`
        : `总耗时 42 ms\n准备完成\n@@NAV_READY 1\n@@VTK_READY\n${commandCapability}@@VTK_FRAME 0\n@@VTK_FRAME 1\n`);
    });
    return child;
  };
  const requireStub = (name) => {
    if (name === 'electron') return electron;
    if (name === 'child_process') return { spawn };
    if (name === './services/pcd_navigation_service') {
      const { PcdNavigationService } = require('./services/pcd_navigation_service');
      return { PcdNavigationService: class extends PcdNavigationService {
        constructor(options) { super({ ...options, spawnProcess: spawn, env: environment }); }
      } };
    }
    if (name === './services/pipeline_data') return require('./services/pipeline_data');
    if (name === 'fs') return fs;
    if (name === 'os') return os;
    if (name === 'path') return path;
    if (name === 'readline') return require('readline');
    if (name === './settings') return configuration.store || {
      readSettings: (...args) => require('./settings').readSettings(...args),
      writeSettings: (...args) => require('./settings').writeSettings(...args),
    };
    throw new Error(`不允许加载模块：${name}`);
  };
  const context = vm.createContext({
    require: requireStub, process: { ...process, env: environment }, console, __dirname, setTimeout, clearTimeout,
  });
  const source = fs.readFileSync(path.join(__dirname, 'main.js'), 'utf8');
  vm.runInContext(source, context, { filename: 'main.js' });
  ready();
  const pipelineData = require('./services/pipeline_data');
  return { handlers, children, lifecycle, app: electron.app,
    owner: windows[0]?.webContents,
    startWindow() { if (windows.length === 0) ready(); return windows[0]; },
    readExport: pipelineData.readExport,
    readNativeExport: pipelineData.readNativeExport };
}

function sender() {
  const events = [];
  return {
    events,
    isDestroyed: () => false,
    send(channel, payload) { events.push({ channel, payload }); },
  };
}

function eventFrom(sender) { return { sender, senderFrame: sender.mainFrame }; }
function mainEvent(harness) { return eventFrom(harness.owner); }

async function run() {
  await testCheckSupersededWhileWaitingForInitialFrame();
  await testNavigationTimeoutCoversBudgetAndClosesViewer();
  await testVtkCommandAckCorrelationAndLegacyTimeout();
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-vtk-test-'));
  const executable = path.join(temporary, 'pcdnav_cli.exe');
  fs.writeFileSync(executable, 'mock');
  const previousCli = process.env.PCDNAV_CLI;
  process.env.PCDNAV_CLI = executable;
  try {
    const settingsStore = require('./settings');
    const profile = path.join(temporary, 'settings-profile');
    const settingsFile = path.join(profile, 'pcd-nav', 'settings.json');
    const settingsHarness = makeHarness(false, true, false, process.env, null, { userData: profile });
    const settingsWindow = settingsHarness.startWindow();
    const settingsEvent = mainEvent(settingsHarness);
    const getSettings = settingsHarness.handlers.get('settings-get');
    const saveSettings = settingsHarness.handlers.get('settings-save');
    assert.equal(saveSettings(settingsEvent, { values: { radius: '9' } }).ok, false,
      '尚未读取配置时不能写默认表单');
    assert(!fs.existsSync(settingsFile), '读取前拒绝保存不得创建配置');
    assert.equal(getSettings({ sender: sender(), senderFrame: {} }).ok, false, '其他窗口不得读取配置');
    assert.equal(getSettings({ ...settingsEvent, senderFrame: {} }).ok, false, '子框架不得读取配置');
    assert.equal(getSettings(settingsEvent).ok, true);
    const initialSettings = { values: { veh: '2.5,1.2,1.6,0.4', radius: '4', vtkPointSize: '3', vtkPointScale: '4' }, checks: { smooth: true } };
    assert.equal(saveSettings(settingsEvent, initialSettings).ok, true);
    settingsWindow.close();
    assert(!settingsWindow.isDestroyed(), '退出前必须等待最后一次表单快照');
    assert.equal(settingsWindow.webContents.events.filter(event => event.channel === 'settings-flush-request').length, 1);
    settingsWindow.close();
    assert.equal(settingsWindow.webContents.events.filter(event => event.channel === 'settings-flush-request').length, 1,
      '重复关闭不得发起多次最终保存');
    const finalSettings = { ...initialSettings, values: { ...initialSettings.values, radius: '6.5' } };
    assert.equal(saveSettings(settingsEvent, finalSettings, true).ok, true, '最后一个尚未失焦输入必须能够保存');
    await delay(5);
    assert(settingsWindow.isDestroyed(), '落盘成功后应继续关闭');
    assert.equal(String(settingsStore.readSettings(settingsFile).settings.values.radius), '6.5');
    assert.equal(settingsStore.readSettings(settingsFile).settings.values.vtkPointSize, '3',
      'VTK 点径必须作为字符串显示设置持久化');
    assert(!Object.hasOwn(settingsStore.readSettings(settingsFile).settings.values, 'vtkPointScale'),
      '旧倍率字段不得继续写入新配置');
    const reopened = makeHarness(false, true, false, process.env, null, { userData: profile });
    const reopenedWindow = reopened.startWindow();
    const reopenedEvent = mainEvent(reopened);
    assert.equal(String(reopened.handlers.get('settings-get')(reopenedEvent).settings.values.radius), '6.5',
      '同一隔离目录重启后必须读回最终配置');
    assert.equal(reopened.handlers.get('settings-get')(reopenedEvent).settings.values.vtkPointSize, '3',
      '同一隔离目录重启后必须读回点径设置');
    reopenedWindow.close();
    reopenedWindow.webContents.emit('render-process-gone');
    assert(reopenedWindow.isDestroyed(), '最终保存期间渲染进程崩溃不能卡住退出');
    assert.equal(String(settingsStore.readSettings(settingsFile).settings.values.radius), '6.5', '崩溃退出不得写默认值');
    const unopened = makeHarness(false, true, false, process.env, null, { userData: profile });
    unopened.startWindow().close();
    assert.equal(String(settingsStore.readSettings(settingsFile).settings.values.radius), '6.5', '尚未初始化页面直接退出应保留旧配置');

    let failWrites = false;
    const failureProfile = path.join(temporary, 'settings-write-failure');
    const failureHarness = makeHarness(false, true, false, process.env, null, {
      userData: failureProfile,
      store: { ...settingsStore, writeSettings(...args) {
        if (failWrites) throw new Error('测试写入失败');
        return settingsStore.writeSettings(...args);
      } },
    });
    const failureWindow = failureHarness.startWindow();
    const failureEvent = mainEvent(failureHarness);
    const initialRead = failureHarness.handlers.get('settings-get')(failureEvent);
    assert.notEqual(String(initialRead.settings.values?.radius), '6.5', '独立userData不得串用其他测试的配置');
    assert(failureHarness.handlers.get('settings-save')(failureEvent, initialSettings).ok);
    await failureHarness.handlers.get('run-pipeline')(failureEvent, { pcd: 'settings.pcd', debugVtk: true });
    const liveChild = failureHarness.children[0];
    const oldFile = fs.readFileSync(path.join(failureProfile, 'pcd-nav', 'settings.json'));
    failWrites = true;
    failureHarness.app.quit();
    assert(!liveChild.commands.includes('close'), '退出配置尚未落盘时不能提前关闭原生会话');
    const failure = failureHarness.handlers.get('settings-save')(failureEvent, finalSettings, true);
    assert(!failure.ok && failure.message.includes('测试写入失败'));
    assert(!failureWindow.isDestroyed(), '保存失败必须保留窗口供重试');
    assert(!liveChild.commands.includes('close'), '保存失败不得丢失现有地图会话');
    assert(fs.readFileSync(path.join(failureProfile, 'pcd-nav', 'settings.json')).equals(oldFile), '失败后旧配置必须保持');
    failWrites = false;
    failureWindow.close();
    assert(failureHarness.handlers.get('settings-save')(failureEvent, finalSettings, true).ok, '失败后应允许重新关闭保存');
    await delay(5);
    assert(failureWindow.isDestroyed());
    assert(liveChild.commands.includes('close'), '最终关闭后应清理原生会话');

    const mainConfiguration = {};
    const mainHarness = makeHarness(false, true, false, process.env, null, mainConfiguration);
    const { handlers, children, readExport, readNativeExport } = mainHarness;
    const runPipeline = handlers.get('run-pipeline');
    const vtkCommand = handlers.get('vtk-command');
    assert.ok(runPipeline && vtkCommand, 'main.js 必须注册运行与 VTK 命令处理器');
    const completionDir = path.join(temporary, 'completion');
    writeExport(completionDir, false);
    assert.equal(readExport(completionDir).payload.completionKind, null, '旧地图不能伪造补全记录');
    const backendMetaDir = path.join(temporary, 'backend-meta');
    writeExport(backendMetaDir, true);
    fs.writeFileSync(path.join(backendMetaDir, 'stage_raw.xyz'), '1 2 3\n4 5 6\n');
    const compatibleExport = readExport(backendMetaDir);
    assert(Array.isArray(compatibleExport.payload.region), '普通 Node 调用必须保留旧 Array 图层类型');
    assert.deepStrictEqual(compatibleExport.stages.raw.xs, [1, 4], '普通 Node 调用必须保留阶段点云对象');
    const compactExport = readExport(backendMetaDir, { includeStageClouds: false, compactLayers: true });
    assert(compactExport.payload.region instanceof Uint8Array, '内嵌视图图层应使用紧凑 Uint8Array');
    assert.deepStrictEqual(compactExport.stages, ['raw'], '内嵌视图只需阶段清单，不跨 IPC 传点云坐标');
    const backendMeta = JSON.parse(fs.readFileSync(path.join(backendMetaDir, 'meta.json'), 'utf8'));
    Object.assign(backendMeta, { backend_id: 'grid_map', backend_label: 'grid_map 高程',
      backend_revision: 'cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4' });
    fs.writeFileSync(path.join(backendMetaDir, 'meta.json'), JSON.stringify(backendMeta));
    assert.equal(readExport(backendMetaDir).payload.meta.backend_label, 'grid_map 高程',
      'schema 2 应保留可选后端元数据，同时旧导出仍可读取');
    backendMeta.backend_id = 'local';
    backendMeta.backend_label = '自实现局部平面';
    backendMeta.backend_revision = '';
    fs.writeFileSync(path.join(backendMetaDir, 'meta.json'), JSON.stringify(backendMeta));
    assert.equal(readExport(backendMetaDir).payload.meta.backend_revision, '',
      '自实现局部平面没有上游版本时必须允许空版本号');
    backendMeta.backend_id = 'csf';
    fs.writeFileSync(path.join(backendMetaDir, 'meta.json'), JSON.stringify(backendMeta));
    assert.throws(() => readExport(backendMetaDir), /缺少可追溯版本/,
      '开源后端必须有固定的四十位上游版本');
    fs.writeFileSync(path.join(completionDir, 'meta.json'), JSON.stringify({
      schema_version: 2, rows: 1, cols: 2, resolution: .2, origin_x: 0, origin_y: 0,
      ground_z: [0, .01], ceiling_z: [null, null], cost: [0, 0],
    }));
    for (const name of ['region', 'base_region', 'lethal', 'inflated', 'occupied', 'unclassified']) {
      fs.writeFileSync(path.join(completionDir, name + '.raw'), Buffer.from([0, 0]));
    }
    fs.writeFileSync(path.join(completionDir, 'layer_mask.raw'), Buffer.from([1, 1]));
    fs.writeFileSync(path.join(completionDir, 'ceiling_known.raw'), Buffer.from([1, 3]));
    fs.writeFileSync(path.join(completionDir, 'completion_kind.raw'), Buffer.from([0, 2]));
    const completionRecords = [{ index: 1, kind: 2, source_cells: [0], observed_point: null,
      clearance_inferred: true, original_ground_z: null, original_ceiling_z: null,
      ground_z: .01, ceiling_z: null, max_prediction_error: .01, max_support_distance: .2 }];
    fs.writeFileSync(path.join(completionDir, 'ground_completion.json'), JSON.stringify(completionRecords));
    const completionPayload = readExport(completionDir).payload;
    assert.deepStrictEqual(Array.from(completionPayload.completionKind), [0, 2]);
    assert.equal(completionPayload.ceilingKnown[1], 3, '推断开放净空必须保留独立状态');
    assert.equal(completionPayload.groundCompletions[0].source_cells[0], 0, '补全证据必须交给界面');
    completionRecords[0].index = 2;
    fs.writeFileSync(path.join(completionDir, 'ground_completion.json'), JSON.stringify(completionRecords));
    assert.throws(() => readExport(completionDir), /补全记录/, '越界补全记录必须拒绝');

    const nativeMetaDir = path.join(temporary, 'native-meta');
    writeNativeExport(nativeMetaDir, 'csf');
    assert.deepStrictEqual(Array.from(readNativeExport(nativeMetaDir).stages),
      ['raw', 'terrain', 'segmentation', 'ground', 'obstacles'], 'CSF 原生阶段必须完整并保持固定顺序');
    const invalidNativeMeta = JSON.parse(fs.readFileSync(path.join(nativeMetaDir, 'native_meta.json'), 'utf8'));
    invalidNativeMeta.stages = ['raw', 'costmap'];
    fs.writeFileSync(path.join(nativeMetaDir, 'native_meta.json'), JSON.stringify(invalidNativeMeta));
    assert.throws(() => readNativeExport(nativeMetaDir), /阶段清单/, '原生元数据不能伪造代价地图阶段');

    for (const key of ['Path', 'PATH']) {
      const harness = makeHarness(false, true, false, {
        PCDNAV_CLI: executable, [key]: 'C:\\原有运行库', PCDNAV_PCL_ROOT: 'D:\\自定义PCL',
      });
      await harness.handlers.get('run-pipeline')(mainEvent(harness), { pcd: 'test.pcd', debugVtk: true });
      const env = harness.children[0].env;
      assert.deepStrictEqual(Object.keys(env).filter(name => name.toLowerCase() === 'path'), ['PATH'],
        '子进程环境只能有一个PATH键');
      assert(env.PATH.split(path.delimiter).includes('C:\\原有运行库'), '复制环境后必须保留原始Path');
      assert(env.PATH.includes(path.join('D:\\自定义PCL', '3rdParty', 'OpenNI2', 'Redist')),
        'PCL运行环境必须包含OpenNI2依赖目录');
      await harness.handlers.get('vtk-command')(mainEvent(harness), 'close');
    }
    const loadFailure = makeHarness(false, true, false, process.env, 0xC0000135);
    const failedLoad = await loadFailure.handlers.get('run-pipeline')(
      mainEvent(loadFailure), { pcd: 'load-failure.pcd', debugVtk: true });
    assert.equal(failedLoad.ok, false, 'DLL加载失败必须报告失败');
    assert(failedLoad.log.includes('C0000135') && failedLoad.log.includes('缺少依赖 DLL'),
      '无标准输出的原生加载失败也必须显示退出原因');

    const firstSender = mainHarness.owner;
    const first = await runPipeline(mainEvent(mainHarness), { pcd: 'first.pcd', debugVtk: true,
      groundVoxel: '6', groundClassify: '0.06', noiseRadius: '0.35', noiseNeighbors: '3' });
    assert.strictEqual(first.ok, true, 'READY 后必须先返回导出的成功结果');
    assert.equal(first.timings.nativeTotalMs, 42, '构建耗时必须读取原生总耗时日志');
    assert(Number.isFinite(first.timings.readExportMs) && first.timings.readExportMs >= 0,
      '导出读取耗时必须来自单独计时');
    assert.deepStrictEqual(Array.from(first.payload.baseRegion), [0], '必须读取 base_region 原始层');
    assert.deepStrictEqual(Array.from(first.payload.layerMask), [0x80],
      '旧未分类实体必须迁移到已占据待定位且清除未知空间位');
    assert.deepStrictEqual(Array.from(first.payload.unclassified), [1],
      '必须读取逐格未分类实体图层');
    assert.deepStrictEqual(Array.from(first.payload.occupied), [1],
      '必须读取已占据高度待定图层');
    assert.deepStrictEqual(Array.from(first.payload.ceilingKnown), [1], '开放净空不得再显示成未知');
    assert(first.payload.region instanceof Uint8Array && first.payload.layerMask instanceof Uint8Array,
      '内嵌地图的字节图层必须以紧凑定型数组返回');
    assert(Array.isArray(first.stages), '内嵌 VTK 仅返回阶段名称清单');
    assert.ok(children[0].commands.length === 0, '初始帧前不得预发视图命令');
    await waitFor(() => firstSender.events.some((event) =>
      event.channel === 'vtk-frame' && event.payload.sequence === 1), '同一输出块中的初始帧未送达');
    assert.equal(firstSender.events.find(event => event.channel === 'vtk-frame' && event.payload.sequence === 1)
      .payload.description, '', '缺少 vtk_stage.txt 的旧版原生输出必须兼容为空说明');

    const viewAck = await vtkCommand(mainEvent(mainHarness), 'view costmap 127 63 640 480');
    assert.strictEqual(viewAck.sequence, 2, '首个 view 命令不得误确认启动帧');
    assert.equal(viewAck.generation, 1, '视图确认必须带上当前地图会话编号');
    for (const size of ['1', '2', '3', '20']) {
      const sizeAck = await vtkCommand(mainEvent(mainHarness), `view costmap 127 63 640 480 ${size}`);
      assert.strictEqual(sizeAck.ok, true, `整数像素点径必须接受：${size}`);
      assert(children[0].commands.includes(`view costmap 127 63 640 480 ${size}`),
        '整数像素点径应原样规范化后转发');
    }
    for (const size of ['0', '0.5', '1.5', '20.1', '21', 'NaN']) {
      await assert.rejects(vtkCommand(mainEvent(mainHarness), `view costmap 127 63 640 480 ${size}`), /允许范围|整数/,
        `超范围或非整数点径必须拒绝：${size}`);
    }
    assert(firstSender.events.filter(event => event.channel === 'vtk-frame')
      .every(event => event.payload.generation === 1), '每张帧都必须关联原生地图会话');
    const allLayerAck = await vtkCommand(mainEvent(mainHarness), 'view costmap 255 63 640 480');
    assert.strictEqual(allLayerAck.ok, true, '第 8 个图层位必须允许显示');
    const focusAck = await vtkCommand(
      mainEvent(mainHarness), 'focus 103.9509773 200.7821655 24');
    assert.strictEqual(focusAck.ok, true, '合法 focus 必须转发并确认新帧');
    assert.ok(children[0].commands.includes('focus 103.9509773 200.7821655 24'),
      'focus 参数必须原样转发给原生 VTK');
    await assert.rejects(vtkCommand(mainEvent(mainHarness), 'focus NaN 200 24'), /允许范围/,
      'focus 必须拒绝 NaN 坐标');
    await assert.rejects(vtkCommand(mainEvent(mainHarness), 'focus 100 200 0'), /允许范围/,
      'focus 必须拒绝零视野高度');
    await assert.rejects(vtkCommand(mainEvent(mainHarness), 'focus 100 200 24 extra'), /不支持/,
      'focus 必须拒绝多余参数');
    await assert.rejects(vtkCommand(mainEvent(mainHarness), 'view costmap 256 0 640 480'), /允许范围/,
                         '区域掩码不得超过 8 位');
    for (const [flag, value] of [['--ground-voxel','6'], ['--ground-classify','0.06'],
      ['--noise-radius','0.35'], ['--noise-min-neighbors','3'],
      ['--time-limit','6'], ['--max-expansions','150000']]) {
      assert.strictEqual(children[0].argv[children[0].argv.indexOf(flag) + 1], value, `未转发参数 ${flag}`);
    }
    assert.strictEqual(children[0].argv[children[0].argv.indexOf('--ground-backend') + 1], 'local',
      '未指定后端必须显式转发 local，避免 CLI 默认值变化导致复用错误');
    assert(!children[0].argv.includes('--inflate'), '主程序建图不得启用膨胀');
    for (const stage of ['filtered', 'rejected', 'terrain', 'ground_completion']) {
      const result = await vtkCommand(mainEvent(mainHarness), `view ${stage} 127 0 640 480`);
      assert.strictEqual(result.ok, true, `去噪阶段未放行：${stage}`);
    }
    await assert.rejects(vtkCommand(mainEvent(mainHarness), 'wheel 1001'), /允许范围/,
                         '滚轮值必须使用统一边界校验');

    const checkWaypoints = handlers.get('check-waypoints');
    const sameMap = { pcd: 'first.pcd', embeddedView: true, start: '0,0', goal: '3,4',
      vehicle: '3,1,1.5,0.5', margin: '.3', radius: '5' };
    const checked = await checkWaypoints(mainEvent(mainHarness), { ...sameMap, goal: undefined,
      timeLimit: 9, maxExpansions: 300000, processingThreads: 16 });
    assert(checked.ok && checked.checks.length === 1, '只有起点也应直接在已有地图上检查车辆');
    assert(children[0].commands.at(-1).endsWith(' 9 300000'),
      '手动预检预算必须传入复用地图会话');
    const frameCountBeforePlan = firstSender.events.filter(event => event.channel === 'vtk-frame').length;
    children[0].planFrameDelayMs = 30;
    const planned = await runPipeline(mainEvent(mainHarness), { ...sameMap,
      timeLimit: 11, maxExpansions: 350000, processingThreads: 16 });
    assert(planned.ok && planned.reusedMap && children.length === 1,
      '只改点位、平面车体尺寸或规划参数不得重新启动点云程序');
    assert.deepStrictEqual(Array.from(planned.planResult.points, point => [point.x, point.y]),
      [[0, 0], [3, 4]], '复用规划必须返回新路径点');
    assert.equal(planned.planResult.elapsed_ms, 3, '轻量规划响应保留C++耗时');
    assert.deepStrictEqual(planned.timings, { readExportMs: 0 },
      '轻量规划不把算法耗时冒充建图总耗时，也不重复读取整图导出');
    assert(children[0].commands.at(-1).endsWith(' 11 350000'),
      '手动规划预算必须传入复用地图会话');
    assert(!Object.hasOwn(planned, 'payload') && !Object.hasOwn(planned, 'stages'),
      '复用规划不得将整图图层或阶段点云重复跨IPC返回');
    assert.equal(firstSender.events.filter(event => event.channel === 'vtk-frame').length, frameCountBeforePlan,
      '规划 IPC 应先返回，不能等待后续 VTK 刷帧');
    await waitFor(() => firstSender.events.filter(event => event.channel === 'vtk-frame').length > frameCountBeforePlan,
      '规划响应后的 VTK 帧仍应正常送达');
    children[0].planFails = true;
    const noRoute = await runPipeline(mainEvent(mainHarness), sameMap);
    assert(!noRoute.ok && noRoute.planResult && noRoute.planResult.points.length === 0 &&
      !Object.hasOwn(noRoute, 'payload'),
      '规划失败返回轻量诊断，不得重复传地图或遗留旧路线');
    children[0].planFails = false;
    const mismatch = await checkWaypoints(mainEvent(mainHarness), { ...sameMap, vehicle: '3,1,2,0.5' });
    assert(mismatch.requiresRebuild, '车高影响障碍分类，修改后不得复用旧地图');
    const completionChanged = await checkWaypoints(mainEvent(mainHarness), { ...sameMap, groundCompletion: false });
    assert(completionChanged.requiresRebuild, '补全开关变化必须使旧地图失效');
    const otherWindow = await checkWaypoints({ sender: sender() }, sameMap);
    assert(!otherWindow.ok && otherWindow.message.includes('只允许主窗口主页面'), '另一窗口必须在 IPC 边界被拒绝');
    const commandCount = children[0].commands.length;
    for (const value of ['NaN,0', '1,2,', '1,2,0\nclose', '1,2,3,4']) {
      const invalid = await checkWaypoints(mainEvent(mainHarness), { ...sameMap, start: value });
      assert(!invalid.ok, '无效坐标必须在主进程边界拒绝');
    }
    assert.equal(children[0].commands.length, commandCount, '错误坐标不得写入子进程');

    const backendHarness = makeHarness();
    const backendOwner = backendHarness.owner;
    const gridOptions = { pcd: 'grid.pcd', embeddedView: true, costmapOnly: true,
      groundBackend: 'grid_map', gridClusterTolerance: '.18', gridMinClusterPoints: '6' };
    await backendHarness.handlers.get('run-pipeline')(mainEvent(backendHarness), gridOptions);
    const gridChild = backendHarness.children[0];
    for (const [flag, value] of [['--ground-backend', 'grid_map'], ['--grid-cluster-tolerance', '.18'],
      ['--grid-min-cluster-points', '6']]) {
      const actual = gridChild.argv[gridChild.argv.indexOf(flag) + 1];
      assert.equal(flag === '--ground-backend' ? actual : Number(actual),
        flag === '--ground-backend' ? value : Number(value), `未转发 ${flag}`);
    }
    const gridPlan = await backendHarness.handlers.get('run-pipeline')(mainEvent(backendHarness), {
      ...gridOptions, costmapOnly: false, start: '0,0', goal: '3,4', vehicle: '3,1,1.5,.5', margin: '.2', radius: '4',
    });
    assert(gridPlan.reusedMap && backendHarness.children.length === 1, '同一后端与参数必须复用已建地图');
    const gridChanged = await backendHarness.handlers.get('check-waypoints')(mainEvent(backendHarness), {
      ...gridOptions, costmapOnly: false, gridClusterTolerance: '.2', start: '0,0', vehicle: '3,1,1.5,.5', margin: '.2', radius: '4',
    });
    assert(gridChanged.requiresRebuild, '当前后端参数变化必须使地图会话失效');
    const backendChanged = await backendHarness.handlers.get('check-waypoints')(mainEvent(backendHarness), {
      ...gridOptions, costmapOnly: false, groundBackend: 'csf', start: '0,0', vehicle: '3,1,1.5,.5', margin: '.2', radius: '4',
    });
    assert(backendChanged.requiresRebuild, '切换地面后端不得复用旧地图');
    const csfOptions = { pcd: 'csf.pcd', embeddedView: true, costmapOnly: true, groundBackend: 'csf',
      csfResolution: '.4', csfThreshold: '.1', csfRigidness: '3', csfIterations: '700', csfSlopeSmoothing: false };
    await backendHarness.handlers.get('run-pipeline')(mainEvent(backendHarness), csfOptions);
    const csfChild = backendHarness.children[1];
    for (const [flag, value] of [['--ground-backend', 'csf'], ['--csf-resolution', '.4'], ['--csf-threshold', '.1'],
      ['--csf-rigidness', '3'], ['--csf-iterations', '700']]) {
      const actual = csfChild.argv[csfChild.argv.indexOf(flag) + 1];
      assert.equal(flag === '--ground-backend' ? actual : Number(actual),
        flag === '--ground-backend' ? value : Number(value), `未转发 ${flag}`);
    }
    assert(csfChild.argv.includes('--csf-no-slope-smoothing'), '关闭 CSF 坡面后处理时必须转发禁用参数');
    assert(!csfChild.argv.includes('--grid-cluster-tolerance'), 'CSF 不得携带 grid_map 专属参数');
    const csfSlopeChanged = await backendHarness.handlers.get('check-waypoints')(mainEvent(backendHarness), {
      ...csfOptions, costmapOnly: false, csfSlopeSmoothing: true, start: '0,0', vehicle: '3,1,1.5,.5', margin: '.2', radius: '4',
    });
    assert(csfSlopeChanged.requiresRebuild, 'CSF 坡面后处理变化必须使地图会话失效');

    const nativeHarness = makeHarness();
    const nativeOwner = nativeHarness.owner;
    const nativeResult = await nativeHarness.handlers.get('run-pipeline')(mainEvent(nativeHarness), {
      nativeOutput: true, embeddedView: true, pcd: 'native-grid.pcd', groundBackend: 'grid_map',
      // 下列项目参数必须被主进程忽略，不能写入原生 CLI。
      roi: '1,2,3,4', vehicle: '8,3,3,1', gridClusterTolerance: '.18', gridMinClusterPoints: '9',
      csfResolution: '.4', start: '1,2', goal: '3,4', planner: 'hybrid',
    });
    assert(nativeResult.ok && nativeResult.nativeOutput && nativeResult.payload === null,
      '原生输出必须作为独立会话返回，不能伪装成代价地图载荷');
    assert.equal(nativeResult.timings.nativeTotalMs, 37, '原生输出必须解析其构建总耗时');
    assert(Number.isFinite(nativeResult.timings.readExportMs) && nativeResult.timings.readExportMs >= 0,
      '原生元数据读取耗时必须有效');
    assert.deepStrictEqual(Array.from(nativeResult.nativeStages), ['raw', 'terrain'], 'grid_map 原生输出只能提供原始点云与高程模型阶段');
    const nativeChild = nativeHarness.children[0];
    assert.deepStrictEqual(Array.from(nativeChild.argv), [
      '--native-output', '--ground-backend', 'grid_map', '--pcd', 'native-grid.pcd',
      '--export-dir', nativeChild.argv[6], '--embedded-view',
    ], '原生 CLI 只能接收协议要求的官方默认参数');
    assert(!nativeChild.argv.some((arg) => ['--save-png', '--roi', '--vehicle', '--start', '--goal', '--planner',
      '--grid-cluster-tolerance', '--grid-min-cluster-points', '--csf-resolution'].includes(arg)),
    '原生 CLI 不得混入任何项目代价图、ROI、车辆或规划参数');
    await waitFor(() => nativeOwner.events.some((event) => event.channel === 'vtk-frame'),
      '原生 VTK 在 NATIVE/VTK READY 前到达的帧必须在会话激活后补发');
    const nativeVtk = await nativeHarness.handlers.get('vtk-command')(mainEvent(nativeHarness),
      'view terrain 255 3 640 480');
    assert(nativeVtk.ok, '原生会话必须支持既有 VTK 视图命令');
    const nativeCheck = await nativeHarness.handlers.get('check-waypoints')(mainEvent(nativeHarness), {
      pcd: 'native-grid.pcd', groundBackend: 'grid_map', start: '1,2', vehicle: '2,1,1.5,.5', margin: '.2', radius: '4',
    });
    assert(!nativeCheck.ok && nativeCheck.requiresRebuild && !nativeChild.commands.some((command) => command.startsWith('check ')),
      '原生会话不得启动整车预检或路径规划');
    await nativeHarness.handlers.get('vtk-command')(mainEvent(nativeHarness), 'close');

    const changeHarness = makeHarness();
    const owner = changeHarness.owner;
    const changingMap = path.join(temporary, 'source.pcd');
    fs.writeFileSync(changingMap, '旧地图');
    const changeOptions = { ...sameMap, pcd: changingMap };
    await changeHarness.handlers.get('run-pipeline')(mainEvent(changeHarness), { ...changeOptions, costmapOnly: true });
    fs.appendFileSync(changingMap, '新内容');
    const changed = await changeHarness.handlers.get('check-waypoints')(mainEvent(changeHarness), changeOptions);
    assert(changed.requiresRebuild, '同路径PCD内容变化必须让会话失效');
    await changeHarness.handlers.get('run-pipeline')(mainEvent(changeHarness), changeOptions);
    assert.equal(changeHarness.children.length, 2, '源文件变化后必须重新建图');
    const currentChild = changeHarness.children[1];
    currentChild.holdNavigation = true;
    const waiting = changeHarness.handlers.get('check-waypoints')(mainEvent(changeHarness), changeOptions);
    await waitFor(() => currentChild.commands.some((cmd) => cmd.startsWith('check ')), '预检请求未发出');
    await changeHarness.handlers.get('vtk-command')(mainEvent(changeHarness), 'close');
    const cancelled = await waiting;
    assert(!cancelled.ok && cancelled.message.includes('已关闭'), '关闭会话必须结束在途预检');

    const pendingDrag = vtkCommand(mainEvent(mainHarness), 'drag rotate 2 3');
    await waitFor(() => children[0].commands.includes('drag rotate 2 3'), '拖动命令未写入子进程');
    const secondSender = firstSender;
    const previousEventCount = secondSender.events.length;
    const fullDescription = '新会话阶段说明：\n完整 UTF-8 中文说明';
    mainConfiguration.stageDescription = fullDescription;
    const secondPromise = runPipeline(mainEvent(mainHarness), { pcd: 'second.pcd', debugVtk: true });
    children[0].stageDescription = '旧会话迟到阶段说明';
    children[0].frame(99);
    const second = await secondPromise;
    await assert.rejects(pendingDrag, /已关闭/, '新任务必须拒绝旧视图待确认命令');
    assert.strictEqual(second.ok, true, '重开嵌入视图必须成功');
    await waitFor(() => secondSender.events.slice(previousEventCount).some(event =>
      event.channel === 'vtk-frame' && event.payload.generation > viewAck.generation),
      '新会话的初始帧必须送达');
    assert(secondSender.events.slice(previousEventCount).filter(event => event.channel === 'vtk-frame')
      .every(event => event.payload.generation > viewAck.generation),
      '重新建图后即使帧号从头开始，也必须携带新的会话编号');
    assert(secondSender.events.slice(previousEventCount).some(event =>
      event.channel === 'vtk-frame' && event.payload.description === fullDescription),
    'VTK 帧必须携带完整 UTF-8 阶段说明');
    assert.ok(children[0].commands.includes('close'), '新任务必须关闭旧嵌入视图');
    assert.ok(!secondSender.events.some((event) =>
      event.channel === 'vtk-frame' && (event.payload.sequence === 99 ||
        event.payload.description === '旧会话迟到阶段说明')), '旧进程帧及说明不得覆写新图');

    const highHarness = makeHarness(false, true, true);
    const highRun = await highHarness.handlers.get('run-pipeline')(
      mainEvent(highHarness), { pcd: 'high.pcd', debugVtk: true });
    assert.strictEqual(highRun.ok, true, '高空占据导出应可读取');
    assert.deepStrictEqual(Array.from(highRun.payload.layerMask), [0x08],
      '已分类高空占据不得被伪造为已占据待定位');
    assert.deepStrictEqual(Array.from(highRun.payload.occupied), [1],
      '高空实体必须保留占据标记');

    const missingFrameHarness = makeHarness(true, false);
    const failedRun = await missingFrameHarness.handlers.get('run-pipeline')(
      mainEvent(missingFrameHarness), { pcd: 'missing-frame.pcd', debugVtk: true });
    assert.strictEqual(failedRun.ok, true, 'READY 导出结果仍应先返回');
    assert.deepStrictEqual(Array.from(failedRun.payload.layerMask), [0x80],
      '旧版 region=7 必须兼容为已占据待定位图层');
    assert.deepStrictEqual(Array.from(failedRun.payload.unclassified), [0],
      '旧版导出缺少 unclassified 时必须回退为空图层');
    assert.deepStrictEqual(Array.from(failedRun.payload.occupied), [1],
      '旧版导出必须从实体区域推导已占据高度待定图层');
    assert.strictEqual(failedRun.payload.ceilingKnown, null, '旧导出没有净空状态时不得伪造开放空间');
    await assert.rejects(
      missingFrameHarness.handlers.get('vtk-command')(mainEvent(missingFrameHarness), 'reset'),
      /初始帧/,
      '缺失初始帧时 VTK 命令不得永久等待',
    );
  } finally {
    if (previousCli === undefined) delete process.env.PCDNAV_CLI;
    else process.env.PCDNAV_CLI = previousCli;
    fs.rmSync(temporary, { recursive: true, force: true });
  }
}

run().then(() => {
  console.log('嵌入式 VTK IPC 回归通过');
}).catch((error) => {
  console.error(`嵌入式 VTK IPC 回归失败：${error.stack || error.message}`);
  process.exitCode = 1;
});
