const { spawn } = require('child_process');
const fs = require('fs');
const os = require('os');
const path = require('path');
const pipeline = require('../pipeline_config');
const {
  mapSignature,
  navigationArguments,
  readExport,
  readNativeExport,
  validateVtkCommand,
} = require('./pipeline_data');

function navigationTimeoutMs(mode, args) {
  if (mode === 'check') return Math.min(2147483647, Math.max(15000, args.count * 250));
  const segments = Math.max(1, args.count - 1);
  // Hybrid 失败后还会尝试栅格回退；PreferAvoid 最坏还会按低障策略重试。
  const attempts = (args.planner === 'hybrid' ? 2 : 1) * 2;
  return Math.min(2147483647, 30000 + segments * (args.timeLimit * attempts * 1000 + 5000));
}

function pipelineTimings(log, readExportMs) {
  const matches = [...String(log).matchAll(/(?:总耗时|原生构建耗时)\s+(\d+(?:\.\d+)?)\s*ms/g)];
  const nativeTotalMs = matches.length ? Number(matches[matches.length - 1][1]) : 0;
  return { nativeTotalMs, readExportMs };
}

function monotonicMs() {
  return Number(process.hrtime.bigint()) / 1e6;
}

class PcdNavigationService {
  constructor({ spawnProcess = spawn, cliPath, tempDir = os.tmpdir(), env = process.env } = {}) {
    this.spawnProcess = spawnProcess;
    this.tempDir = tempDir;
    this.env = env;
    this.executable = cliPath || this.resolveCliPath();
    this.running = false;
    this.lastExport = null;
    this.activeViewer = null;
    this.viewerGeneration = 0;
    this.navigationSequence = 0;
  }

  resolveCliPath() {
    if (this.env.PCDNAV_CLI) return this.env.PCDNAV_CLI;
    const root = path.resolve(__dirname, '..', '..');
    const candidates = [
      path.join(root, 'native_nav', 'build', 'bin', 'Release', 'pcdnav_cli.exe'),
      path.join(root, 'native_nav', 'build', 'bin', 'pcdnav_cli.exe'),
    ];
    return candidates.find((candidate) => fs.existsSync(candidate)) || candidates[0];
  }

  isActiveViewer(viewer) {
    return !!viewer && this.activeViewer === viewer && !viewer.closed;
  }

  emitLog(viewer, text) {
    if (!text) return;
    try { viewer.onLog(text); } catch (_) { /* 页面可能正在关闭。 */ }
  }

  rejectNavigation(viewer, reason) {
    if (!viewer.navAck) return;
    const ack = viewer.navAck;
    viewer.navAck = null;
    clearTimeout(ack.timeout);
    ack.reject(new Error(reason));
  }

  rejectFrameAck(viewer, reason, commandId) {
    if (!viewer.frameAck) return;
    const ack = viewer.frameAck;
    if (commandId !== undefined && ack.commandId !== commandId) return;
    viewer.frameAck = null;
    clearTimeout(ack.timeout);
    ack.reject(new Error(reason));
  }

  rejectInitialFrame(viewer, reason) {
    if (viewer.initialFrameReady) return;
    viewer.initialFrameReady = true;
    viewer.rejectInitialFrame(new Error(reason));
  }

  closeViewer(viewer) {
    if (!viewer || viewer.closed) return;
    viewer.closed = true;
    if (this.activeViewer === viewer) this.activeViewer = null;
    this.rejectInitialFrame(viewer, '嵌入式 VTK 视图已关闭');
    this.rejectFrameAck(viewer, '嵌入式 VTK 视图已关闭');
    this.rejectNavigation(viewer, '地图会话已关闭');
    try {
      viewer.child.stdin.end('close\n');
    } catch (_) {
      // 子进程已经退出时无需额外处理。
    }
    const timer = setTimeout(() => {
      if (!viewer.child.killed && viewer.child.exitCode === null) viewer.child.kill();
    }, 1000);
    timer.unref();
  }

  closeSession(sessionKey) {
    if (this.activeViewer && this.activeViewer.sessionKey === String(sessionKey)) {
      this.closeViewer(this.activeViewer);
    }
  }

  closeActiveSession() {
    this.closeViewer(this.activeViewer);
  }

  resetMapSession(sessionKey) {
    this.closeSession(sessionKey);
    this.lastExport = null;
  }

  latestMapImage() {
    if (!this.lastExport) return null;
    return [
      path.join(this.lastExport, 'vtk_frame.png'),
      path.join(this.lastExport, 'costmap.png'),
    ].find((file) => fs.existsSync(file)) || null;
  }

  async publishLatestFrame(viewer) {
    if (viewer.readingFrame) return;
    viewer.readingFrame = true;
    try {
      while (this.isActiveViewer(viewer) && viewer.payloadReady &&
             viewer.pendingFrameSequence !== null) {
        const sequence = viewer.pendingFrameSequence;
        const commandId = viewer.pendingFrameCommandId;
        viewer.pendingFrameSequence = null;
        viewer.pendingFrameCommandId = null;
        let png, description;
        try {
          [png, description] = await Promise.all([
            fs.promises.readFile(path.join(viewer.exportDir, 'vtk_frame.png')),
            fs.promises.readFile(path.join(viewer.exportDir, 'vtk_stage.txt'), 'utf8').catch(error => {
              // 兼容尚未提供独立阶段说明的原生程序。
              if (error.code === 'ENOENT') return '';
              throw error;
            }),
          ]);
        } catch (error) {
          this.emitLog(viewer, `[VTK 帧读取失败] ${error.message}\n`);
          if (!viewer.initialFrameReady) this.rejectInitialFrame(viewer, '无法读取嵌入式 VTK 初始帧');
          if (viewer.frameAck && this.matchesFrameAck(viewer.frameAck, sequence, commandId)) {
            this.rejectFrameAck(viewer, '无法读取嵌入式 VTK 帧', viewer.frameAck.commandId);
          }
          continue;
        }
        if (!this.isActiveViewer(viewer)) return;
        viewer.lastDeliveredSequence = sequence;
        try {
          viewer.onFrame({
            image: `data:image/png;base64,${png.toString('base64')}`,
            sequence,
            description,
            generation: viewer.generation,
          });
        } catch (_) { /* 页面可能正在关闭。 */ }
        if (!viewer.initialFrameReady) {
          viewer.initialFrameReady = true;
          viewer.resolveInitialFrame();
        }
        if (viewer.frameAck && this.matchesFrameAck(viewer.frameAck, sequence, commandId)) {
          const ack = viewer.frameAck;
          viewer.frameAck = null;
          clearTimeout(ack.timeout);
          ack.resolve({ ok: true, sequence, generation: viewer.generation });
        }
      }
    } finally {
      viewer.readingFrame = false;
      if (this.isActiveViewer(viewer) && viewer.payloadReady && viewer.pendingFrameSequence !== null) {
        void this.publishLatestFrame(viewer);
      }
    }
  }

  matchesFrameAck(ack, sequence, commandId) {
    return ack.commandId === null
      ? commandId === null && sequence >= ack.minimumSequence
      : commandId === ack.commandId;
  }

  queueFrame(viewer, sequence, commandId = null) {
    if (!this.isActiveViewer(viewer) || !Number.isSafeInteger(sequence) || sequence < 0 ||
        sequence <= viewer.lastSeenSequence) return;
    viewer.lastSeenSequence = sequence;
    viewer.pendingFrameSequence = Math.max(viewer.pendingFrameSequence ?? -1, sequence);
    viewer.pendingFrameCommandId = commandId;
    if (viewer.payloadReady) void this.publishLatestFrame(viewer);
  }

  queueVtkCommand(viewer, command) {
    const execute = async () => {
      if (!this.isActiveViewer(viewer) || !viewer.ready) {
        throw new Error('没有可用的嵌入式 VTK 视图');
      }
      await viewer.initialFramePromise;
      if (!this.isActiveViewer(viewer)) throw new Error('嵌入式 VTK 视图已关闭');
      return new Promise((resolve, reject) => {
        const commandId = viewer.vtkCommandsVersion === 1 ? ++viewer.vtkCommandSequence : null;
        if (commandId !== null && !Number.isSafeInteger(commandId)) {
          reject(new Error('VTK命令编号超出有效范围'));
          return;
        }
        const minimumSequence = viewer.lastSeenSequence + 1;
        const timeout = setTimeout(() => {
          this.rejectFrameAck(viewer, '等待嵌入式 VTK 帧超时', commandId);
          if (commandId === null) this.closeViewer(viewer);
        }, 5000);
        viewer.frameAck = { commandId, minimumSequence, resolve, reject, timeout };
        try {
          const line = commandId === null ? command : `vtk ${commandId} ${command}`;
          viewer.child.stdin.write(`${line}\n`, (error) => {
            if (error) this.rejectFrameAck(viewer, `发送 VTK 命令失败：${error.message}`, commandId);
          });
        } catch (error) {
          this.rejectFrameAck(viewer, `发送 VTK 命令失败：${error.message}`, commandId);
        }
      });
    };
    const queued = viewer.commandTail.then(execute, execute);
    viewer.commandTail = queued.catch(() => {});
    return queued;
  }

  queueNavigation(viewer, mode, args) {
    const checkSequence = mode === 'check' ? ++viewer.checkSequence : null;
    if (mode === 'plan') ++viewer.checkSequence;
    const execute = async () => {
      if (mode === 'check' && checkSequence !== viewer.checkSequence) {
        return { ok: false, superseded: true, message: '预检请求已被更新请求取代' };
      }
      if (!this.isActiveViewer(viewer) || !viewer.ready) throw new Error('地图会话已失效，请重新构建');
      await viewer.initialFramePromise;
      if (!this.isActiveViewer(viewer)) throw new Error('地图会话已关闭');
      if (mode === 'check' && checkSequence !== viewer.checkSequence) {
        return { ok: false, superseded: true, message: '预检请求已被更新请求取代' };
      }
      return new Promise((resolve, reject) => {
        const id = ++this.navigationSequence;
        const timeout = setTimeout(() => {
          this.rejectNavigation(viewer, '等待原生规划响应超时，请重新构建地图');
          this.closeViewer(viewer);
        }, navigationTimeoutMs(mode, args));
        viewer.navAck = { id, resolve, reject, timeout };
        try {
          viewer.child.stdin.write(`${mode} ${id} ${args.text}\n`, (error) => {
            if (error) this.rejectNavigation(viewer, `发送规划请求失败：${error.message}`);
          });
        } catch (error) { this.rejectNavigation(viewer, `发送规划请求失败：${error.message}`); }
      });
    };
    const queued = viewer.commandTail.then(execute, execute);
    viewer.commandTail = queued.catch(() => {});
    return queued;
  }

  async checkWaypoints(options, { sessionKey } = {}) {
    try {
      if (!options || typeof options !== 'object') throw new Error('预检参数无效');
      const viewer = this.activeViewer;
      if (!this.isActiveViewer(viewer) || !viewer.ready || viewer.sessionKey !== String(sessionKey) ||
          viewer.mapSignature !== mapSignature(options)) {
        return { ok: false, requiresRebuild: true, message: '当前参数或地图已改变，请重新构建代价地图后预检' };
      }
      if (!viewer.navSupported) return { ok: false, requiresRebuild: true, message: '请重新编译原生程序并构建地图，以启用车辆预检' };
      if (this.running) return { ok: false, message: '正在规划，请等待完成后预检' };
      return await this.queueNavigation(viewer, 'check', navigationArguments(options, 'check'));
    } catch (error) { return { ok: false, message: error.message }; }
  }

  async vtkCommand(command, { sessionKey } = {}) {
    const normalized = validateVtkCommand(command);
    const viewer = this.activeViewer;
    if (!this.isActiveViewer(viewer) || !viewer.ready || viewer.sessionKey !== String(sessionKey)) {
      throw new Error('没有可用的嵌入式 VTK 视图');
    }
    if (normalized === 'close') {
      this.closeViewer(viewer);
      return { ok: true, closed: true };
    }
    return this.queueVtkCommand(viewer, normalized);
  }

  buildArguments(options, nativeOutput, exportDir, embeddedView, groundBackend) {
    const argv = nativeOutput
      ? ['--native-output', '--ground-backend', groundBackend, '--pcd', options.pcd,
        '--export-dir', exportDir, '--embedded-view']
      : ['--pcd', options.pcd, '--export-dir', exportDir,
        '--save-png', path.join(exportDir, 'costmap.png')];
    if (!nativeOutput) {
      if (embeddedView) argv.push('--embedded-view');
      argv.push(...pipeline.cliArguments(options));
      if (options.start) argv.push('--start', options.start);
      if (options.goal) argv.push('--goal', options.goal);
      if (options.vehicle) argv.push('--vehicle', options.vehicle);
      if (options.radius) argv.push('--min-turn-radius', String(options.radius));
      if (options.margin !== undefined && options.margin !== '') argv.push('--safety-margin', String(options.margin));
      if (options.planner) argv.push('--planner', options.planner);
      if (options.allowReverse) argv.push('--allow-reverse');
      if (options.noSmooth) argv.push('--no-smooth');
      if (options.autoGoals) argv.push('--auto-goals');
      if (options.costmapOnly) argv.push('--costmap-only');
      for (const via of options.via || []) argv.push('--via', String(via));
      if (options.inspect) argv.push('--inspect', options.inspect);
      if (options.roi) argv.push('--roi', options.roi);
    }
    return argv;
  }

  buildEnvironment() {
    const env = { ...this.env };
    const pclRoot = env.PCDNAV_PCL_ROOT || 'D:\\DevTools\\PCL 1.12.1';
    // Windows 的 Path/PATH 在复制成普通对象后大小写敏感，合并后只传一个键。
    const pathKeys = Object.keys(env).filter((key) => key.toLowerCase() === 'path');
    const inheritedPath = pathKeys.map((key) => env[key]).filter(Boolean).join(path.delimiter);
    for (const key of pathKeys) delete env[key];
    env.PATH = [
      path.join(pclRoot, 'bin'),
      path.join(pclRoot, '3rdParty', 'VTK', 'bin'),
      path.join(pclRoot, '3rdParty', 'Boost', 'bin'),
      path.join(pclRoot, '3rdParty', 'OpenNI2', 'Redist'),
      inheritedPath,
    ].join(path.delimiter);
    return env;
  }

  async runPipeline(options, { sessionKey = 'service', onLog, onFrame = () => {} } = {}) {
    let logForwarded = false;
    const forwardLog = (text) => {
      if (!text || typeof onLog !== 'function') return;
      logForwarded = true;
      try { onLog(text); } catch (_) { /* 页面可能正在关闭。 */ }
    };
    if (this.running) return { ok: false, log: '已有任务正在运行，请先完成当前任务。' };
    if (!options || typeof options !== 'object') return { ok: false, log: '运行参数无效' };
    const nativeOutput = options.nativeOutput === true;
    let signature = null;
    if (nativeOutput) {
      if (typeof options.pcd !== 'string' || !options.pcd.trim()) {
        return { ok: false, log: '原生算法输出需要选择 PCD 文件' };
      }
      if (!['grid_map', 'csf'].includes(options.groundBackend)) {
        return { ok: false, log: '原生算法输出仅支持 grid_map 或 csf 后端' };
      }
    } else {
      try { signature = mapSignature(options); }
      catch (error) { return { ok: false, log: error.message }; }
    }
    const current = this.activeViewer;
    if (!nativeOutput && !options.costmapOnly && !options.autoGoals && !options.inspect &&
        options.start && options.goal && this.isActiveViewer(current) && current.ready &&
        current.navSupported && current.sessionKey === String(sessionKey) && current.mapSignature === signature) {
      this.running = true;
      try {
        const args = navigationArguments(options, 'plan');
        this.emitLog({ onLog: forwardLog }, '复用已构建代价地图，正在检查车辆位姿并规划路径…\n');
        const result = await this.queueNavigation(current, 'plan', args);
        if (!result.ok) throw new Error(result.message || '原生规划请求失败');
        this.emitLog({ onLog: forwardLog }, `${result.message}；规划耗时 ${result.elapsed_ms ?? '未知'} ms（未重建地图）\n`);
        return { ok: !!result.success, reusedMap: true, planResult: result, exportDir: current.exportDir,
          timings: { readExportMs: 0 }, logForwarded };
      } catch (error) {
        this.emitLog({ onLog: forwardLog }, `规划失败：${error.message}\n`);
        return { ok: false, log: error.message, reusedMap: true, logForwarded };
      } finally { this.running = false; }
    }
    if (!fs.existsSync(this.executable)) return { ok: false, log: `CLI 不存在: ${this.executable}` };

    this.closeActiveSession();
    this.lastExport = null;
    const exportDir = fs.mkdtempSync(path.join(this.tempDir, 'pcdnav-'));
    const embeddedView = nativeOutput || options.embeddedView === true || options.debugVtk === true;
    const groundBackend = options.groundBackend === undefined ? 'local' : options.groundBackend;
    const argv = this.buildArguments(options, nativeOutput, exportDir, embeddedView, groundBackend);
    const env = this.buildEnvironment();
    this.running = true;
    try {
      return await new Promise((resolve) => {
        const child = this.spawnProcess(this.executable, argv, { windowsHide: true, env });
        let resolveInitialFrame;
        let rejectInitialFramePromise;
        const initialFramePromise = new Promise((resolveInitial, rejectInitial) => {
          resolveInitialFrame = resolveInitial;
          rejectInitialFramePromise = rejectInitial;
        });
        initialFramePromise.catch(() => {});
        const viewer = {
          child,
          sessionKey: String(sessionKey),
          onLog: forwardLog,
          onFrame,
          exportDir,
          generation: ++this.viewerGeneration,
          closed: false,
          ready: false,
          payloadReady: false,
          initialFrameReady: false,
          initialFramePromise,
          resolveInitialFrame,
          rejectInitialFrame: rejectInitialFramePromise,
          readingFrame: false,
          pendingFrameSequence: null,
          pendingFrameCommandId: null,
          lastSeenSequence: -1,
          lastDeliveredSequence: -1,
          frameAck: null,
          navAck: null,
          navSupported: false,
          checkSequence: 0,
          nativeOutput,
          vtkCommandsVersion: 0,
          vtkCommandSequence: 0,
          nativeReady: false,
          vtkReady: false,
          mapSignature: signature,
          exported: null,
          native: null,
          commandTail: Promise.resolve(),
        };
        if (embeddedView) this.activeViewer = viewer;
        let log = '';
        let readExportMs = 0;
        let settled = false;
        const settle = (result) => {
          if (settled) return;
          settled = true;
          resolve({ ...result, logForwarded });
        };
        const appendLog = (text) => {
          log += text;
          this.emitLog(viewer, text);
        };
        let stdoutRemainder = '';
        let stderrRemainder = '';
        const flushStdoutRemainder = () => {
          if (!stdoutRemainder) return;
          const line = stdoutRemainder;
          stdoutRemainder = '';
          handleOutputLine(line);
        };
        const flushStderrRemainder = () => {
          if (!stderrRemainder) return;
          appendLog(`${stderrRemainder}\n`);
          stderrRemainder = '';
        };
        const flushOutputRemainders = () => {
          flushStdoutRemainder();
          flushStderrRemainder();
        };
        const activateEmbeddedViewer = () => {
          if (!this.isActiveViewer(viewer) || viewer.ready) return;
          viewer.ready = true;
          try {
            const readStarted = monotonicMs();
            const exported = readExport(exportDir, { includeStageClouds: false, compactLayers: true });
            readExportMs += monotonicMs() - readStarted;
            viewer.exported = exported;
            viewer.payloadReady = true;
            if (fs.existsSync(path.join(exportDir, 'costmap.png'))) this.lastExport = exportDir;
            settle({
              ok: Boolean(exported.payload.result.success),
              code: null,
              log,
              exportDir,
              payload: exported.payload,
              stages: exported.stages,
              timings: pipelineTimings(log, readExportMs),
            });
            void this.publishLatestFrame(viewer);
          } catch (error) {
            appendLog(`\n[导出读取失败] ${error}`);
            this.closeViewer(viewer);
            settle({ ok: false, log, exportDir, payload: null, stages: null });
          }
        };
        const activateNativeViewer = () => {
          if (!this.isActiveViewer(viewer) || viewer.ready || !viewer.nativeReady || !viewer.vtkReady) return;
          viewer.ready = true;
          try {
            const readStarted = monotonicMs();
            const native = readNativeExport(exportDir);
            readExportMs += monotonicMs() - readStarted;
            viewer.native = native;
            viewer.payloadReady = true;
            if (fs.existsSync(path.join(exportDir, 'vtk_frame.png'))) this.lastExport = exportDir;
            settle({ ok: true, code: null, log, exportDir, nativeOutput: true,
              nativeMeta: native.meta, nativeStages: native.stages, payload: null, stages: null,
              timings: pipelineTimings(log, readExportMs) });
            void this.publishLatestFrame(viewer);
          } catch (error) {
            appendLog(`\n[原生输出读取失败] ${error}`);
            this.closeViewer(viewer);
            settle({ ok: false, log, exportDir, nativeOutput: true, payload: null, stages: null });
          }
        };
        const handleOutputLine = (line) => {
          if (line.startsWith('@@PIPELINE_STAGE ')) {
            appendLog(`${line}\n`);
            return;
          }
          if (line === '@@NAV_READY 1') {
            if (viewer.nativeOutput) appendLog('[协议错误] 原生算法输出不应启用车辆规划\n');
            else viewer.navSupported = true;
            return;
          }
          if (line === '@@VTK_COMMANDS 1') {
            viewer.vtkCommandsVersion = 1;
            return;
          }
          const navigation = /^@@NAV_RESULT (\d+) (.*)$/.exec(line);
          if (navigation) {
            const ack = viewer.navAck;
            if (this.isActiveViewer(viewer) && ack && ack.id === Number(navigation[1])) {
              try {
                const result = JSON.parse(navigation[2]);
                if (!result || typeof result !== 'object' || typeof result.ok !== 'boolean') {
                  throw new Error('原生规划响应格式无效');
                }
                viewer.navAck = null;
                clearTimeout(ack.timeout);
                ack.resolve(result);
              } catch (error) { this.rejectNavigation(viewer, `原生规划响应无效：${error.message}`); }
            }
            return;
          }
          if (line === '@@NATIVE_READY') {
            if (!viewer.nativeOutput) appendLog('[协议错误] 代价地图会话不应输出原生结果标记\n');
            else {
              viewer.nativeReady = true;
              activateNativeViewer();
            }
            return;
          }
          if (line === '@@VTK_READY') {
            viewer.vtkReady = true;
            if (viewer.nativeOutput) activateNativeViewer();
            else activateEmbeddedViewer();
            return;
          }
          const vtkCommandError = /^@@VTK_ERROR (\d+) (.*)$/.exec(line);
          if (vtkCommandError) {
            const commandId = Number(vtkCommandError[1]);
            const message = vtkCommandError[2] || '视图操作失败';
            appendLog(`[VTK 错误] ${message}\n`);
            this.rejectFrameAck(viewer, message, commandId);
            return;
          }
          const vtkError = /^@@VTK_ERROR(?:\s+(.*))?$/.exec(line);
          if (vtkError) {
            const message = vtkError[1] || '视图操作失败';
            appendLog(`[VTK 错误] ${message}\n`);
            this.rejectFrameAck(viewer, message, null);
            return;
          }
          const frame = /^@@VTK_FRAME\s+(\d+)(?:\s+(\d+))?$/.exec(line);
          if (frame) {
            const commandId = frame[2] === undefined ? null : Number(frame[2]);
            if (commandId !== null && (!Number.isSafeInteger(commandId) || commandId <= 0)) {
              appendLog('[原生协议错误] VTK命令编号无效，已忽略帧响应。\n');
              return;
            }
            this.queueFrame(viewer, Number(frame[1]), commandId);
            return;
          }
          if (line.startsWith('@@')) {
            appendLog('[原生协议错误] 收到未识别的内部消息，已隐藏协议内容。\n');
            return;
          }
          appendLog(`${line}\n`);
        };
        child.stdout.setEncoding('utf8');
        child.stdout.on('data', (chunk) => {
          const lines = (stdoutRemainder + chunk).split(/\r?\n/);
          stdoutRemainder = lines.pop();
          for (const line of lines) handleOutputLine(line);
        });
        child.stdout.on('end', flushStdoutRemainder);
        child.stderr.setEncoding('utf8');
        child.stderr.on('data', (chunk) => {
          const lines = (stderrRemainder + chunk).split(/\r?\n/);
          stderrRemainder = lines.pop();
          for (const line of lines) appendLog(`${line}\n`);
        });
        child.stderr.on('end', flushStderrRemainder);
        child.on('error', (error) => {
          appendLog(`[启动失败] ${error}\n`);
          if (embeddedView) this.closeViewer(viewer);
          settle({ ok: false, log, exportDir, payload: null, stages: null });
        });
        child.on('close', (code, signal) => {
          flushOutputRemainders();
          if (!viewer.closed && code !== 0) {
            const exit = code == null ? `信号 ${signal || '未知'}` : `${code}（0x${(code >>> 0).toString(16).toUpperCase()}）`;
            const reason = (code >>> 0) === 0xC0000135 ? '：缺少依赖 DLL，请检查 PCL/OpenNI2 运行库路径' : '';
            appendLog(`[原生程序退出] ${exit}${reason}\n`);
          }
          if (embeddedView) {
            if (this.activeViewer === viewer) this.activeViewer = null;
            if (!viewer.closed) {
              viewer.closed = true;
              this.rejectInitialFrame(viewer, '嵌入式 VTK 进程已退出');
              this.rejectFrameAck(viewer, '嵌入式 VTK 进程已退出');
              this.rejectNavigation(viewer, '原生地图进程已退出，请重新构建');
            }
            if (!viewer.ready) settle({ ok: false, code, log, exportDir, payload: null, stages: null });
            return;
          }
          try {
            const readStarted = monotonicMs();
            const exported = readExport(exportDir);
            readExportMs += monotonicMs() - readStarted;
            if (fs.existsSync(path.join(exportDir, 'costmap.png'))) this.lastExport = exportDir;
            settle({
              ok: code === 0 && Boolean(exported.payload.result.success),
              code,
              log,
              exportDir,
              payload: exported.payload,
              stages: exported.stages,
              timings: pipelineTimings(log, readExportMs),
            });
          } catch (error) {
            appendLog(`\n[导出读取失败] ${error}`);
            settle({ ok: false, code, log, exportDir, payload: null, stages: null });
          }
        });
      });
    } finally { this.running = false; }
  }
}

module.exports = { PcdNavigationService };
