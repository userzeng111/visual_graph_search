'use strict';

const assert = require('assert');
const { EventEmitter } = require('events');
const fs = require('fs');
const os = require('os');
const path = require('path');
const { PassThrough, Writable } = require('stream');
const vm = require('vm');
const { PcdNavigationService } = require('./services/pcd_navigation_service');

const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

async function waitFor(predicate, message) {
  for (let attempt = 0; attempt < 100; ++attempt) {
    if (predicate()) return;
    await delay(5);
  }
  throw new Error(message);
}

class MockChild extends EventEmitter {
  constructor() {
    super();
    this.stdout = new PassThrough();
    this.stderr = new PassThrough();
    this.killed = false;
    this.exitCode = null;
    this.commands = [];
    this.stdin = new Writable({
      write: (chunk, _encoding, callback) => {
        this.commands.push(String(chunk).trim());
        callback();
      },
    });
  }

  close(code = 0) {
    if (this.exitCode !== null) return;
    this.exitCode = code;
    let remaining = 2;
    const streamsClosed = () => {
      if (--remaining === 0) this.emit('close', code);
    };
    this.stdout.once('end', streamsClosed);
    this.stderr.once('end', streamsClosed);
    this.stdout.end();
    this.stderr.end();
  }

  kill() {
    this.killed = true;
    this.close(1);
  }
}

function writeNativeExport(exportDir) {
  fs.mkdirSync(exportDir, { recursive: true });
  fs.writeFileSync(path.join(exportDir, 'native_meta.json'), JSON.stringify({
    schema_version: 1,
    mode: 'native_output',
    backend_id: 'grid_map',
    backend_label: '测试 grid_map 输出',
    backend_revision: 'a'.repeat(40),
    stages: ['raw', 'terrain'],
    parameters: {},
  }));
  fs.writeFileSync(path.join(exportDir, 'vtk_frame.png'), Buffer.from('测试帧'));
}

function nativeHarness(tempDir, onSpawn) {
  fs.mkdirSync(tempDir, { recursive: true });
  const executable = path.join(tempDir, 'fake-cli.exe');
  fs.writeFileSync(executable, '');
  const children = [];
  const service = new PcdNavigationService({
    cliPath: executable,
    tempDir,
    env: process.env,
    spawnProcess: (_command, argv) => {
      const child = new MockChild();
      children.push(child);
      const exportDir = argv[argv.indexOf('--export-dir') + 1];
      writeNativeExport(exportDir);
      onSpawn(child, exportDir);
      return child;
    },
  });
  return { service, children };
}

function extractFunction(source, name, nextName) {
  const start = source.indexOf(`function ${name}(`);
  assert(start >= 0, `找不到 ${name}`);
  const end = nextName
    ? source.indexOf(`\nfunction ${nextName}(`, start)
    : source.indexOf('cvNav.addEventListener', start);
  assert(end > start, `无法定位 ${name} 的结尾`);
  return source.slice(start, end);
}

function testControllerLogFunctions() {
  const controllerPath = path.join(__dirname, 'controllers', 'app_controller.js');
  const source = fs.readFileSync(controllerPath, 'utf8');
  let visible = '';
  const nodes = {
    log: { textContent: '', scrollTop: 0, scrollHeight: 0 },
    statusNav: { textContent: '' },
  };
  const context = {
    $: (id) => nodes[id],
    log: (message) => { visible += `${message}\n`; },
    state: { running: false },
    view: { updatePipelineStage: () => '' },
    activePlanningElapsedMs: null,
    pipelineLogBuffer: '',
  };
  const functions = [
    extractFunction(source, 'showPipelineLog', 'reportPipelineFailure'),
    extractFunction(source, 'reportPipelineFailure', 'handlePipelineLogLine'),
    extractFunction(source, 'handlePipelineLogLine', 'handlePipelineLog'),
    extractFunction(source, 'handlePipelineLog', 'flushPipelineLog'),
    extractFunction(source, 'flushPipelineLog'),
  ].join('\n');
  vm.runInNewContext(`${functions}\nglobalThis.api = { reportPipelineFailure, handlePipelineLog, flushPipelineLog };`, context);

  context.api.handlePipelineLog('第一段中文');
  context.api.handlePipelineLog('换行\n末行中文');
  context.api.flushPipelineLog();
  assert.strictEqual(nodes.log.textContent, '第一段中文换行\n末行中文\n', '日志分块与末行应以正常换行显示');

  nodes.log.textContent = '';
  context.api.handlePipelineLog('@@PIPELINE_STAGE {"stage":"terrain"}\n');
  assert.strictEqual(nodes.log.textContent, '', '阶段协议应被消费，不泄漏到日志窗');
  context.api.handlePipelineLog('@@VTK_ERROR 渲染器失败\n');
  context.api.handlePipelineLog('@@PRIVATE_TOKEN 不应显示\n');
  assert(nodes.log.textContent.includes('[VTK 错误] 渲染器失败'), 'VTK 错误应显示中文可读详情');
  assert(nodes.log.textContent.includes('隐藏协议内容'), '未知内部协议应显示安全提示');
  assert(!nodes.log.textContent.includes('PRIVATE_TOKEN'), '未知内部协议的内容不得泄漏');

  visible = '';
  context.api.reportPipelineFailure({
    log: '[VTK 错误] 渲染器失败\n', message: '渲染器失败', logForwarded: true,
  }, '失败');
  assert.strictEqual(visible, '', '已经实时转发的具体错误不得再次从返回日志重复显示');
  context.api.reportPipelineFailure({ message: 'CLI 启动失败：缺少依赖 DLL', logForwarded: false }, '失败');
  assert(visible.includes('CLI 启动失败：缺少依赖 DLL'), '未实时转发的返回错误详情应显示');
}

function testViewLogNewline() {
  const source = fs.readFileSync(path.join(__dirname, 'views', 'app_view.js'), 'utf8');
  const start = source.indexOf('function log(message) {');
  const end = source.indexOf('\n}', start) + 2;
  assert(start >= 0 && end > 1, '找不到 View 日志函数');
  const body = source.slice(start, end);
  let textContent = '';
  const context = { $: () => ({ get textContent() { return textContent; }, set textContent(value) { textContent = value; }, scrollTop: 0, scrollHeight: 0 }) };
  vm.runInNewContext(`${body}\nlog('日志行');`, context);
  assert.strictEqual(textContent, '日志行\n', 'View 日志必须写入真实换行符');
}

async function testChunkedLogsAndProtocolFiltering(tempDir) {
  const { service, children } = nativeHarness(tempDir, (child) => {
    process.nextTick(() => {
      const stdout = Buffer.from([
        '普通中文日志\n',
        '@@PIPELINE_STAGE {"stage":"terrain"}\n',
        '@@VTK_ERROR 显示故障\n',
        '@@PRIVATE_TOKEN 隐藏内容\n',
        '@@NATIVE_READY\n',
        '@@VTK_READY',
      ].join(''));
      const splitAt = stdout.indexOf(Buffer.from('中文')) + 1;
      child.stdout.write(stdout.subarray(0, splitAt));
      child.stdout.write(stdout.subarray(splitAt));

      const stderr = Buffer.from('stderr中文末行');
      const stderrSplit = stderr.indexOf(Buffer.from('中文')) + 1;
      child.stderr.write(stderr.subarray(0, stderrSplit));
      child.stderr.write(stderr.subarray(stderrSplit));
      child.close(0);
    });
  });
  const streamed = [];
  const result = await service.runPipeline({ nativeOutput: true, pcd: '测试.pcd', groundBackend: 'grid_map' }, {
    sessionKey: 'log-audit',
    onLog: (text) => streamed.push(text),
  });
  const output = streamed.join('');
  assert.strictEqual(result.ok, true, '构造的原生输出应能正常读取');
  assert.strictEqual(result.logForwarded, true, '服务应标记日志已实时转发');
  assert(result.log.length > 0 && output.includes(result.log), '返回日志必须是已实时转发日志的子集');
  assert.strictEqual((output.match(/普通中文日志/g) || []).length, 1, 'stdout 行不得因缓冲刷新重复');
  assert(output.includes('普通中文日志\n'), 'stdout 中文日志应保留');
  assert(output.includes('stderr中文末行\n'), 'stderr 分块 UTF-8 与末行应保留');
  assert(output.includes('@@PIPELINE_STAGE {"stage":"terrain"}\n'), '阶段协议必须继续送往 controller');
  assert(output.includes('[VTK 错误] 显示故障\n'), 'VTK 错误协议应转成可读错误');
  assert(output.includes('隐藏协议内容'), '未知协议应只显示安全提示');
  assert(!output.includes('PRIVATE_TOKEN') && !output.includes('隐藏内容'), '未知协议正文不能泄漏');
  assert(!service.activeViewer, '原生子进程退出后不得遗留活动 Viewer');
  assert.strictEqual(children.length, 1);
}

async function testReadyWithPartialFrameAndVtkError(tempDir) {
  let releaseInitialOutput;
  const firstOutput = new Promise((resolve) => { releaseInitialOutput = resolve; });
  const { service, children } = nativeHarness(tempDir, (child) => {
    process.nextTick(() => {
      child.stdout.write('@@NATIVE_READY\n@@VTK_READY\n@@VTK_FRAME 3');
      releaseInitialOutput();
    });
  });
  const frames = [];
  const logs = [];
  const resultPromise = service.runPipeline({ nativeOutput: true, pcd: '帧测试.pcd', groundBackend: 'grid_map' }, {
    sessionKey: 'log-frame',
    onLog: (text) => logs.push(text),
    onFrame: (frame) => frames.push(frame),
  });
  await firstOutput;
  const result = await resultPromise;
  const child = children[0];
  await delay(0);
  assert.strictEqual(result.ok, true, 'READY 消息应完成原生视图加载');
  assert.strictEqual(frames.length, 0, 'READY 同一块中的不完整帧协议不得提前解析');

  child.stdout.write('\n');
  await waitFor(() => frames.length === 1, '完整帧协议换行后应送达视图');
  const pending = service.vtkCommand('reset', { sessionKey: 'log-frame' });
  await waitFor(() => child.commands.includes('reset'), 'VTK 命令应进入原生进程');
  child.stdout.write('@@VTK_ERROR 测试渲染故障\n');
  await assert.rejects(pending, /测试渲染故障/, 'VTK_ERROR 应以具体错误拒绝等待中的帧请求');
  assert(logs.join('').includes('[VTK 错误] 测试渲染故障'), 'VTK 错误详情应同时进入运行日志');
  service.closeActiveSession();
  child.close(0);
}

async function run() {
  testControllerLogFunctions();
  testViewLogNewline();
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-log-test-'));
  try {
    await testChunkedLogsAndProtocolFiltering(path.join(temporary, 'stream'));
    await testReadyWithPartialFrameAndVtkError(path.join(temporary, 'frame'));
  } finally {
    fs.rmSync(temporary, { recursive: true, force: true });
  }
}

run().then(() => {
  console.log('Electron 日志链路回归通过');
}).catch((error) => {
  console.error(`Electron 日志链路回归失败：${error.stack || error.message}`);
  process.exitCode = 1;
});
