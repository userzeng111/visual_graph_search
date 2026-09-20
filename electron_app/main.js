const { app, BrowserWindow, ipcMain, dialog } = require('electron');
const { spawn } = require('child_process');
const fs = require('fs');
const os = require('os');
const path = require('path');

function cliPath() {
  if (process.env.PCDNAV_CLI) return process.env.PCDNAV_CLI;
  const candidates = [
    path.join(__dirname, '..', 'native_nav', 'build', 'bin', 'Release', 'pcdnav_cli.exe'),
    path.join(__dirname, '..', 'native_nav', 'build', 'bin', 'pcdnav_cli.exe'),
  ];
  return candidates.find((candidate) => fs.existsSync(candidate)) || candidates[0];
}

function createWindow() {
  const window = new BrowserWindow({
    width: 1400,
    height: 920,
    webPreferences: {
      preload: path.join(__dirname, 'preload.js'),
      contextIsolation: true,
      nodeIntegration: false,
    },
  });
  window.loadFile(path.join(__dirname, 'index.html'));
}

function relayLog(sender, text) {
  if (text && !sender.isDestroyed()) sender.send('pipeline-log', text);
}

function parseXyz(file, maxPoints = 120000) {
  if (!fs.existsSync(file)) return null;
  const lines = fs.readFileSync(file, 'utf8').split(/\r?\n/);
  const step = Math.max(1, Math.ceil(lines.length / maxPoints));
  const xs = [], ys = [], zs = [];
  for (let index = 0; index < lines.length; index += step) {
    const values = lines[index].trim().split(/\s+/);
    if (values.length < 3) continue;
    xs.push(+values[0]); ys.push(+values[1]); zs.push(+values[2]);
  }
  return { xs, ys, zs };
}

function readExport(exportDir) {
  const meta = JSON.parse(fs.readFileSync(path.join(exportDir, 'meta.json'), 'utf8'));
  const result = JSON.parse(fs.readFileSync(path.join(exportDir, 'path.json'), 'utf8'));
  const region = fs.readFileSync(path.join(exportDir, 'region.raw'));
  const baseRegion = fs.readFileSync(path.join(exportDir, 'base_region.raw'));
  const lethal = fs.readFileSync(path.join(exportDir, 'lethal.raw'));
  const inflated = fs.readFileSync(path.join(exportDir, 'inflated.raw'));
  const layerMaskPath = path.join(exportDir, 'layer_mask.raw');
  const exportedLayerMask = fs.existsSync(layerMaskPath) ? fs.readFileSync(layerMaskPath) : null;
  const unclassifiedPath = path.join(exportDir, 'unclassified.raw');
  const exportedUnclassified = fs.existsSync(unclassifiedPath) ? fs.readFileSync(unclassifiedPath) : null;
  const occupiedPath = path.join(exportDir, 'occupied.raw');
  const exportedOccupied = fs.existsSync(occupiedPath) ? fs.readFileSync(occupiedPath) : null;
  const size = meta.rows * meta.cols;
  if (meta.schema_version !== 2 || !Number.isSafeInteger(meta.rows) ||
      !Number.isSafeInteger(meta.cols) || !Number.isSafeInteger(size) || size <= 0 ||
      region.length !== size || baseRegion.length !== size || lethal.length !== size ||
      inflated.length !== size || meta.ground_z?.length !== size ||
      meta.ceiling_z?.length !== size || meta.cost?.length !== size ||
      (meta.reference_ground_z !== undefined && meta.reference_ground_z.length !== size) ||
      (exportedLayerMask !== null && exportedLayerMask.length !== size) ||
      (exportedUnclassified !== null && exportedUnclassified.length !== size) ||
      (exportedOccupied !== null && exportedOccupied.length !== size)) {
    throw new Error('地图版本或图层长度不一致，请重新构建并运行 C++ 程序');
  }
  const layerMask = exportedLayerMask || region.map((value) =>
    value >= 0 && value <= 7 ? (1 << value) : (1 << 5));
  const unclassified = exportedUnclassified || region.map(() => 0);
  const occupied = exportedOccupied || region.map((_value, index) =>
    unclassified[index] || (layerMask[index] & 0x8e) !== 0 ? 1 : 0);
  for (let index = 0; index < size; ++index) {
    if (unclassified[index]) layerMask[index] = (layerMask[index] | 0x80) & ~0x20;
    else if (occupied[index]) layerMask[index] &= ~0x20;
  }
  return {
    payload: {
      meta,
      path: result.points || [],
      rows: meta.rows,
      cols: meta.cols,
      region: Array.from(region),
      baseRegion: Array.from(baseRegion),
      lethal: Array.from(lethal),
      inflated: Array.from(inflated),
      layerMask: Array.from(layerMask),
      unclassified: Array.from(unclassified),
      occupied: Array.from(occupied),
      result,
    },
    stages: {
      raw: parseXyz(path.join(exportDir, 'stage_raw.xyz')),
      voxel: parseXyz(path.join(exportDir, 'stage_voxel.xyz')),
      filtered: parseXyz(path.join(exportDir, 'stage_filtered.xyz')),
      rejected: parseXyz(path.join(exportDir, 'stage_rejected.xyz')),
      ground: parseXyz(path.join(exportDir, 'stage_ground.xyz')),
      candidates: parseXyz(path.join(exportDir, 'stage_candidates.xyz')),
      obstacles: parseXyz(path.join(exportDir, 'stage_obstacles.xyz')),
      relative: parseXyz(path.join(exportDir, 'stage_relative.xyz')),
    },
  };
}

let running = false;
let lastExport = null;
let activeViewer = null;
let viewerGeneration = 0;

function isActiveViewer(viewer) {
  return activeViewer === viewer && !viewer.closed;
}

function rejectFrameAck(viewer, reason) {
  if (!viewer.frameAck) return;
  const ack = viewer.frameAck;
  viewer.frameAck = null;
  clearTimeout(ack.timeout);
  ack.reject(new Error(reason));
}

function rejectInitialFrame(viewer, reason) {
  if (viewer.initialFrameReady) return;
  viewer.initialFrameReady = true;
  viewer.rejectInitialFrame(new Error(reason));
}

function closeViewer(viewer) {
  if (!viewer || viewer.closed) return;
  viewer.closed = true;
  if (activeViewer === viewer) activeViewer = null;
  rejectInitialFrame(viewer, '嵌入式 VTK 视图已关闭');
  rejectFrameAck(viewer, '嵌入式 VTK 视图已关闭');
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

function closeActiveViewer() {
  closeViewer(activeViewer);
}

async function publishLatestFrame(viewer) {
  if (viewer.readingFrame) return;
  viewer.readingFrame = true;
  try {
    while (isActiveViewer(viewer) && viewer.payloadReady &&
           viewer.pendingFrameSequence !== null) {
      const sequence = viewer.pendingFrameSequence;
      viewer.pendingFrameSequence = null;
      let png;
      try {
        png = await fs.promises.readFile(path.join(viewer.exportDir, 'vtk_frame.png'));
      } catch (error) {
        relayLog(viewer.sender, `[VTK 帧读取失败] ${error.message}\n`);
        if (!viewer.initialFrameReady) {
          rejectInitialFrame(viewer, '无法读取嵌入式 VTK 初始帧');
        }
        if (viewer.frameAck && sequence >= viewer.frameAck.minimumSequence) {
          rejectFrameAck(viewer, '无法读取嵌入式 VTK 帧');
        }
        continue;
      }
      if (!isActiveViewer(viewer)) return;
      viewer.lastDeliveredSequence = sequence;
      if (!viewer.sender.isDestroyed()) {
        viewer.sender.send('vtk-frame', {
          image: `data:image/png;base64,${png.toString('base64')}`,
          sequence,
        });
      }
      if (!viewer.initialFrameReady) {
        viewer.initialFrameReady = true;
        viewer.resolveInitialFrame();
      }
      if (viewer.frameAck && sequence >= viewer.frameAck.minimumSequence) {
        const ack = viewer.frameAck;
        viewer.frameAck = null;
        clearTimeout(ack.timeout);
        ack.resolve({ ok: true, sequence });
      }
    }
  } finally {
    viewer.readingFrame = false;
    if (isActiveViewer(viewer) && viewer.payloadReady &&
        viewer.pendingFrameSequence !== null) {
      void publishLatestFrame(viewer);
    }
  }
}

function queueFrame(viewer, sequence) {
  if (!isActiveViewer(viewer) || !Number.isSafeInteger(sequence) || sequence < 0 ||
      sequence <= viewer.lastSeenSequence) {
    return;
  }
  viewer.lastSeenSequence = sequence;
  viewer.pendingFrameSequence = Math.max(viewer.pendingFrameSequence ?? -1, sequence);
  if (viewer.payloadReady) void publishLatestFrame(viewer);
}

function boundedNumber(text, name, minimum, maximum, integer = false) {
  if (typeof text !== 'string' || text.length === 0) throw new Error(`${name} 缺失`);
  const value = Number(text);
  if (!Number.isFinite(value) || value < minimum || value > maximum ||
      (integer && !Number.isInteger(value))) {
    throw new Error(`${name} 超出允许范围`);
  }
  return value;
}

function validateVtkCommand(command) {
  if (typeof command !== 'string' || command.length > 256) throw new Error('VTK 命令无效');
  const parts = command.trim().split(/\s+/);
  const stages = new Set(['raw', 'voxel', 'filtered', 'rejected', 'patches',
                          'segmentation', 'relative', 'ground', 'obstacles', 'costmap', 'top']);
  if (parts[0] === 'view' && parts.length === 6 && stages.has(parts[1])) {
    const regionMask = boundedNumber(parts[2], '区域掩码', 0, 255, true);
    const overlayMask = boundedNumber(parts[3], '覆盖层掩码', 0, 63, true);
    const width = boundedNumber(parts[4], '视图宽度', 320, 1920, true);
    const height = boundedNumber(parts[5], '视图高度', 240, 1080, true);
    return `view ${parts[1]} ${regionMask} ${overlayMask} ${width} ${height}`;
  }
  if (parts[0] === 'focus' && parts.length === 4) {
    const x = boundedNumber(parts[1], '焦点 X', -1000000, 1000000);
    const y = boundedNumber(parts[2], '焦点 Y', -1000000, 1000000);
    const height = boundedNumber(parts[3], '视野高度', 0.001, 1000000);
    return `focus ${x} ${y} ${height}`;
  }
  if (parts[0] === 'drag' && parts.length === 4 &&
      ['rotate', 'pan', 'zoom'].includes(parts[1])) {
    const dx = boundedNumber(parts[2], '拖动 X', -1000, 1000);
    const dy = boundedNumber(parts[3], '拖动 Y', -1000, 1000);
    return `drag ${parts[1]} ${dx} ${dy}`;
  }
  if (parts[0] === 'wheel' && parts.length === 2) {
    return `wheel ${boundedNumber(parts[1], '滚轮值', -1000, 1000)}`;
  }
  if ((parts[0] === 'reset' || parts[0] === 'close') && parts.length === 1) {
    return parts[0];
  }
  throw new Error('不支持的 VTK 命令');
}

function queueVtkCommand(viewer, command) {
  const execute = async () => {
    if (!isActiveViewer(viewer) || !viewer.ready) {
      throw new Error('没有可用的嵌入式 VTK 视图');
    }
    await viewer.initialFramePromise;
    if (!isActiveViewer(viewer)) throw new Error('嵌入式 VTK 视图已关闭');
    return new Promise((resolve, reject) => {
      const minimumSequence = viewer.lastSeenSequence + 1;
      const timeout = setTimeout(() => {
        rejectFrameAck(viewer, '等待嵌入式 VTK 帧超时');
      }, 5000);
      viewer.frameAck = { minimumSequence, resolve, reject, timeout };
      try {
        viewer.child.stdin.write(`${command}\n`, (error) => {
          if (error) rejectFrameAck(viewer, `发送 VTK 命令失败：${error.message}`);
        });
      } catch (error) {
        rejectFrameAck(viewer, `发送 VTK 命令失败：${error.message}`);
      }
    });
  };
  const queued = viewer.commandTail.then(execute, execute);
  viewer.commandTail = queued.catch(() => {});
  return queued;
}

ipcMain.handle('pick-pcd', async () => {
  const selection = await dialog.showOpenDialog({
    properties: ['openFile'],
    filters: [{ name: 'PCD', extensions: ['pcd'] }],
  });
  if (selection.canceled) return null;
  closeActiveViewer();
  lastExport = null;
  return selection.filePaths[0];
});

ipcMain.handle('save-map', async () => {
  if (!lastExport) return null;
  const source = [
    path.join(lastExport, 'vtk_frame.png'),
    path.join(lastExport, 'costmap.png'),
  ].find((file) => fs.existsSync(file));
  if (!source) return null;
  const selection = await dialog.showSaveDialog({
    defaultPath: '代价地图.png',
    filters: [{ name: 'PNG', extensions: ['png'] }],
  });
  if (selection.canceled) return null;
  fs.copyFileSync(source, selection.filePath);
  return selection.filePath;
});

ipcMain.handle('vtk-command', async (_event, command) => {
  const normalized = validateVtkCommand(command);
  const viewer = activeViewer;
  if (!isActiveViewer(viewer) || !viewer.ready) {
    throw new Error('没有可用的嵌入式 VTK 视图');
  }
  if (normalized === 'close') {
    closeViewer(viewer);
    return { ok: true, closed: true };
  }
  return queueVtkCommand(viewer, normalized);
});

ipcMain.handle('run-pipeline', async (event, options) => {
  if (running) return { ok: false, log: '已有任务正在运行，请先完成当前任务。' };
  if (!options || typeof options !== 'object') return { ok: false, log: '运行参数无效' };
  const executable = cliPath();
  if (!fs.existsSync(executable)) return { ok: false, log: `CLI 不存在: ${executable}` };

  closeActiveViewer();
  lastExport = null;
  const exportDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-'));
  const embeddedView = options.embeddedView === true || options.debugVtk === true;
  const argv = ['--pcd', options.pcd, '--export-dir', exportDir,
                '--save-png', path.join(exportDir, 'costmap.png')];
  if (embeddedView) argv.push('--embedded-view');
  if (options.resolution) argv.push('--resolution', String(options.resolution));
  if (options.voxel) argv.push('--voxel', String(options.voxel));
  if (options.terrainLimits) argv.push('--terrain-limits');
  if (options.obstacleGroundRadius) argv.push('--obstacle-ground-radius', String(options.obstacleGroundRadius));
  if (options.noiseRadius) argv.push('--noise-radius', String(options.noiseRadius));
  if (options.noiseNeighbors) argv.push('--noise-min-neighbors', String(options.noiseNeighbors));
  if (options.groundClassify) argv.push('--ground-classify', String(options.groundClassify));
  if (options.minInlierRatio) argv.push('--min-inlier-ratio', String(options.minInlierRatio));
  if (options.minCoverageRatio) argv.push('--min-coverage-ratio', String(options.minCoverageRatio));
  if (options.groundClusterTolerance) argv.push('--ground-cluster-tolerance', String(options.groundClusterTolerance));
  if (options.start) argv.push('--start', options.start);
  if (options.goal) argv.push('--goal', options.goal);
  if (options.vehicle) argv.push('--vehicle', options.vehicle);
  if (options.groundVoxel) argv.push('--ground-voxel', String(options.groundVoxel));
  if (options.groundInlier) argv.push('--ground-inlier', String(options.groundInlier));
  if (options.supportRadius) argv.push('--support-radius', String(options.supportRadius));
  if (options.maxStep) argv.push('--max-step', String(options.maxStep));
  if (options.radius) argv.push('--min-turn-radius', String(options.radius));
  if (options.margin) argv.push('--safety-margin', String(options.margin));
  if (options.planner) argv.push('--planner', options.planner);
  if (options.allowReverse) argv.push('--allow-reverse');
  if (options.noSmooth) argv.push('--no-smooth');
  if (options.inflate) argv.push('--inflate');
  if (options.autoGoals) argv.push('--auto-goals');
  if (options.costmapOnly) argv.push('--costmap-only');
  for (const via of options.via || []) argv.push('--via', String(via));
  if (options.inspect) argv.push('--inspect', options.inspect);
  if (options.roi) argv.push('--roi', options.roi);

  const env = { ...process.env };
  const pclRoot = env.PCDNAV_PCL_ROOT || 'D:\\DevTools\\PCL 1.12.1';
  env.PATH = [
    path.join(pclRoot, 'bin'),
    path.join(pclRoot, '3rdParty', 'VTK', 'bin'),
    path.join(pclRoot, '3rdParty', 'Boost', 'bin'),
    env.PATH || '',
  ].join(path.delimiter);

  running = true;
  try {
    return await new Promise((resolve) => {
      const child = spawn(executable, argv, { windowsHide: true, env });
      let resolveInitialFrame;
      let rejectInitialFramePromise;
      const initialFramePromise = new Promise((resolveInitial, rejectInitial) => {
        resolveInitialFrame = resolveInitial;
        rejectInitialFramePromise = rejectInitial;
      });
      initialFramePromise.catch(() => {});
      const viewer = {
        child,
        sender: event.sender,
        exportDir,
        generation: ++viewerGeneration,
        closed: false,
        ready: false,
        payloadReady: false,
        initialFrameReady: false,
        initialFramePromise,
        resolveInitialFrame,
        rejectInitialFrame: rejectInitialFramePromise,
        readingFrame: false,
        pendingFrameSequence: null,
        lastSeenSequence: -1,
        lastDeliveredSequence: -1,
        frameAck: null,
        commandTail: Promise.resolve(),
      };
      if (embeddedView) activeViewer = viewer;
      let log = '';
      let settled = false;
      const settle = (result) => {
        if (settled) return;
        settled = true;
        resolve(result);
      };
      const appendLog = (text) => {
        log += text;
        relayLog(event.sender, text);
      };
      const activateEmbeddedViewer = () => {
        if (!isActiveViewer(viewer) || viewer.ready) return;
        viewer.ready = true;
        try {
          const exported = readExport(exportDir);
          viewer.payloadReady = true;
          if (fs.existsSync(path.join(exportDir, 'costmap.png'))) lastExport = exportDir;
          settle({
            ok: Boolean(exported.payload.result.success),
            code: null,
            log,
            exportDir,
            payload: exported.payload,
            stages: exported.stages,
          });
          void publishLatestFrame(viewer);
        } catch (error) {
          appendLog(`\n[导出读取失败] ${error}`);
          closeViewer(viewer);
          settle({ ok: false, log, exportDir, payload: null, stages: null });
        }
      };
      const handleOutputLine = (line) => {
        if (line === '@@VTK_READY') {
          activateEmbeddedViewer();
          return;
        }
        const frame = /^@@VTK_FRAME\s+(\d+)$/.exec(line);
        if (frame) {
          queueFrame(viewer, Number(frame[1]));
          return;
        }
        appendLog(`${line}\n`);
      };
      let stdoutRemainder = '';
      child.stdout.setEncoding('utf8');
      child.stdout.on('data', (chunk) => {
        const lines = (stdoutRemainder + chunk).split(/\r?\n/);
        stdoutRemainder = lines.pop();
        for (const line of lines) handleOutputLine(line);
      });
      child.stdout.on('end', () => {
        if (stdoutRemainder) handleOutputLine(stdoutRemainder);
      });
      child.stderr.setEncoding('utf8');
      child.stderr.on('data', appendLog);
      child.on('error', (error) => {
        appendLog(`[启动失败] ${error}\n`);
        if (embeddedView) closeViewer(viewer);
        settle({ ok: false, log, exportDir, payload: null, stages: null });
      });
      child.on('close', (code) => {
        if (embeddedView) {
          if (activeViewer === viewer) activeViewer = null;
          if (!viewer.closed) {
            viewer.closed = true;
            rejectInitialFrame(viewer, '嵌入式 VTK 进程已退出');
            rejectFrameAck(viewer, '嵌入式 VTK 进程已退出');
          }
          if (!viewer.ready) {
            settle({ ok: false, code, log, exportDir, payload: null, stages: null });
          }
          return;
        }
        try {
          const exported = readExport(exportDir);
          if (fs.existsSync(path.join(exportDir, 'costmap.png'))) lastExport = exportDir;
          settle({
            ok: code === 0 && Boolean(exported.payload.result.success),
            code,
            log,
            exportDir,
            payload: exported.payload,
            stages: exported.stages,
          });
        } catch (error) {
          appendLog(`\n[导出读取失败] ${error}`);
          settle({ ok: false, code, log, exportDir, payload: null, stages: null });
        }
      });
    });
  } finally {
    running = false;
  }
});

app.whenReady().then(createWindow);
app.on('window-all-closed', () => {
  closeActiveViewer();
  if (process.platform !== 'darwin') app.quit();
});
app.on('before-quit', () => closeActiveViewer());
