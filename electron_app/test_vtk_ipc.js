'use strict';

const assert = require('assert');
const { EventEmitter } = require('events');
const fs = require('fs');
const os = require('os');
const path = require('path');
const { PassThrough, Writable } = require('stream');
const vm = require('vm');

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
    fs.writeFileSync(path.join(exportDir, 'layer_mask.raw'), Buffer.from([normalHigh ? 0x08 : 0x20]));
    fs.writeFileSync(path.join(exportDir, 'unclassified.raw'), Buffer.from([normalHigh ? 0 : 1]));
    fs.writeFileSync(path.join(exportDir, 'occupied.raw'), Buffer.from([1]));
  }
  fs.writeFileSync(path.join(exportDir, 'costmap.png'), Buffer.from('地图'));
  fs.writeFileSync(path.join(exportDir, 'vtk_frame.png'), Buffer.from('初始帧'));
}

class MockChild extends EventEmitter {
  constructor(exportDir) {
    super();
    this.exportDir = exportDir;
    this.stdout = new PassThrough();
    this.stderr = new PassThrough();
    this.killed = false;
    this.exitCode = null;
    this.commands = [];
    this.nextSequence = 2;
    this.stdin = new Writable({
      write: (chunk, _encoding, callback) => {
        const command = String(chunk).trim();
        this.commands.push(command);
        if (command === 'close') process.nextTick(() => this.close(0));
        if (command.startsWith('view ') || command.startsWith('focus ') || command === 'reset') {
          this.frame(this.nextSequence++);
        }
        callback();
      },
    });
  }

  frame(sequence) {
    fs.writeFileSync(path.join(this.exportDir, 'vtk_frame.png'), Buffer.from(`帧${sequence}`));
    this.stdout.write(`@@VTK_FRAME ${sequence}\n`);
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

function makeHarness(missingInitialFrame = false, includeLayerMask = true, normalHigh = false) {
  const handlers = new Map();
  const children = [];
  const electron = {
    app: { whenReady: () => ({ then() {} }), on() {} },
    BrowserWindow: class {},
    ipcMain: { handle(name, callback) { handlers.set(name, callback); } },
    dialog: {},
  };
  const spawn = (_executable, argv) => {
    const exportDir = argv[argv.indexOf('--export-dir') + 1];
    writeExport(exportDir, includeLayerMask, normalHigh);
    if (missingInitialFrame) fs.rmSync(path.join(exportDir, 'vtk_frame.png'));
    const child = new MockChild(exportDir);
    child.argv = argv;
    children.push(child);
    process.nextTick(() => {
      child.stdout.write('准备完成\n@@VTK_READY\n@@VTK_FRAME 0\n@@VTK_FRAME 1\n');
    });
    return child;
  };
  const requireStub = (name) => {
    if (name === 'electron') return electron;
    if (name === 'child_process') return { spawn };
    if (name === 'fs') return fs;
    if (name === 'os') return os;
    if (name === 'path') return path;
    if (name === 'readline') return require('readline');
    throw new Error(`不允许加载模块：${name}`);
  };
  const context = vm.createContext({
    require: requireStub, process, console, __dirname, setTimeout, clearTimeout,
  });
  const source = fs.readFileSync(path.join(__dirname, 'main.js'), 'utf8');
  vm.runInContext(source, context, { filename: 'main.js' });
  return { handlers, children };
}

function sender() {
  const events = [];
  return {
    events,
    isDestroyed: () => false,
    send(channel, payload) { events.push({ channel, payload }); },
  };
}

async function run() {
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-vtk-test-'));
  const executable = path.join(temporary, 'pcdnav_cli.exe');
  fs.writeFileSync(executable, 'mock');
  const previousCli = process.env.PCDNAV_CLI;
  process.env.PCDNAV_CLI = executable;
  try {
    const { handlers, children } = makeHarness();
    const runPipeline = handlers.get('run-pipeline');
    const vtkCommand = handlers.get('vtk-command');
    assert.ok(runPipeline && vtkCommand, 'main.js 必须注册运行与 VTK 命令处理器');

    const firstSender = sender();
    const first = await runPipeline({ sender: firstSender }, { pcd: 'first.pcd', debugVtk: true,
      groundVoxel: '6', groundClassify: '0.06', noiseRadius: '0.35', noiseNeighbors: '3' });
    assert.strictEqual(first.ok, true, 'READY 后必须先返回导出的成功结果');
    assert.deepStrictEqual(Array.from(first.payload.baseRegion), [0], '必须读取 base_region 原始层');
    assert.deepStrictEqual(Array.from(first.payload.layerMask), [0x80],
      '旧未分类实体必须迁移到已占据待定位且清除未知空间位');
    assert.deepStrictEqual(Array.from(first.payload.unclassified), [1],
      '必须读取逐格未分类实体图层');
    assert.deepStrictEqual(Array.from(first.payload.occupied), [1],
      '必须读取已占据高度待定图层');
    assert.ok(children[0].commands.length === 0, '初始帧前不得预发视图命令');
    await waitFor(() => firstSender.events.some((event) =>
      event.channel === 'vtk-frame' && event.payload.sequence === 1), '同一输出块中的初始帧未送达');

    const viewAck = await vtkCommand({ sender: firstSender }, 'view costmap 127 63 640 480');
    assert.strictEqual(viewAck.sequence, 2, '首个 view 命令不得误确认启动帧');
    const allLayerAck = await vtkCommand({ sender: firstSender }, 'view costmap 255 63 640 480');
    assert.strictEqual(allLayerAck.ok, true, '第 8 个图层位必须允许显示');
    const focusAck = await vtkCommand(
      { sender: firstSender }, 'focus 103.9509773 200.7821655 24');
    assert.strictEqual(focusAck.ok, true, '合法 focus 必须转发并确认新帧');
    assert.ok(children[0].commands.includes('focus 103.9509773 200.7821655 24'),
      'focus 参数必须原样转发给原生 VTK');
    await assert.rejects(vtkCommand({ sender: firstSender }, 'focus NaN 200 24'), /允许范围/,
      'focus 必须拒绝 NaN 坐标');
    await assert.rejects(vtkCommand({ sender: firstSender }, 'focus 100 200 0'), /允许范围/,
      'focus 必须拒绝零视野高度');
    await assert.rejects(vtkCommand({ sender: firstSender }, 'focus 100 200 24 extra'), /不支持/,
      'focus 必须拒绝多余参数');
    await assert.rejects(vtkCommand({ sender: firstSender }, 'view costmap 256 0 640 480'), /允许范围/,
                         '区域掩码不得超过 8 位');
    for (const [flag, value] of [['--ground-voxel','6'], ['--ground-classify','0.06'],
      ['--noise-radius','0.35'], ['--noise-min-neighbors','3']]) {
      assert.strictEqual(children[0].argv[children[0].argv.indexOf(flag) + 1], value, `未转发参数 ${flag}`);
    }
    assert(!children[0].argv.includes('--inflate'), '主程序建图不得启用膨胀');
    for (const stage of ['filtered', 'rejected']) {
      const result = await vtkCommand({ sender: firstSender }, `view ${stage} 127 0 640 480`);
      assert.strictEqual(result.ok, true, `去噪阶段未放行：${stage}`);
    }
    await assert.rejects(vtkCommand({ sender: firstSender }, 'wheel 1001'), /允许范围/,
                         '滚轮值必须使用统一边界校验');

    const pendingDrag = vtkCommand({ sender: firstSender }, 'drag rotate 2 3');
    await waitFor(() => children[0].commands.includes('drag rotate 2 3'), '拖动命令未写入子进程');
    const secondSender = sender();
    const secondPromise = runPipeline({ sender: secondSender }, { pcd: 'second.pcd', debugVtk: true });
    children[0].frame(99);
    const second = await secondPromise;
    await assert.rejects(pendingDrag, /已关闭/, '新任务必须拒绝旧视图待确认命令');
    assert.strictEqual(second.ok, true, '重开嵌入视图必须成功');
    assert.ok(children[0].commands.includes('close'), '新任务必须关闭旧嵌入视图');
    assert.ok(!secondSender.events.some((event) =>
      event.channel === 'vtk-frame' && event.payload.sequence === 99), '旧进程帧不得覆写新图');

    const highHarness = makeHarness(false, true, true);
    const highRun = await highHarness.handlers.get('run-pipeline')(
      { sender: sender() }, { pcd: 'high.pcd', debugVtk: true });
    assert.strictEqual(highRun.ok, true, '高空占据导出应可读取');
    assert.deepStrictEqual(Array.from(highRun.payload.layerMask), [0x08],
      '已分类高空占据不得被伪造为已占据待定位');
    assert.deepStrictEqual(Array.from(highRun.payload.occupied), [1],
      '高空实体必须保留占据标记');

    const missingFrameHarness = makeHarness(true, false);
    const failedRun = await missingFrameHarness.handlers.get('run-pipeline')(
      { sender: sender() }, { pcd: 'missing-frame.pcd', debugVtk: true });
    assert.strictEqual(failedRun.ok, true, 'READY 导出结果仍应先返回');
    assert.deepStrictEqual(Array.from(failedRun.payload.layerMask), [0x80],
      '旧版 region=7 必须兼容为已占据待定位图层');
    assert.deepStrictEqual(Array.from(failedRun.payload.unclassified), [0],
      '旧版导出缺少 unclassified 时必须回退为空图层');
    assert.deepStrictEqual(Array.from(failedRun.payload.occupied), [1],
      '旧版导出必须从实体区域推导已占据高度待定图层');
    await assert.rejects(
      missingFrameHarness.handlers.get('vtk-command')({ sender: sender() }, 'reset'),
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
