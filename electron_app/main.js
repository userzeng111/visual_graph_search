const { app, BrowserWindow, ipcMain, dialog } = require('electron');
const { spawn } = require('child_process');
const fs = require('fs');
const os = require('os');
const path = require('path');
const { readSettings, writeSettings } = require('./settings');

let mainWindow = null;
let savedSettings = null;
let settingsFile = null;
let rendererSettingsLoaded = false;
let settingsClosePending = false;
let settingsCloseAllowed = false;

function checkSettingsSender(event) {
  if (!mainWindow || mainWindow.isDestroyed() || event.sender !== mainWindow.webContents ||
      event.senderFrame !== mainWindow.webContents.mainFrame) {
    throw new Error('只允许主窗口读取或保存配置');
  }
}

ipcMain.handle('settings-get', (event) => {
  try {
    checkSettingsSender(event);
    settingsFile = path.join(app.getPath('userData'), 'pcd-nav', 'settings.json');
    const result = readSettings(settingsFile);
    savedSettings = result.settings;
    rendererSettingsLoaded = true;
    return { ok: true, ...result, path: settingsFile };
  } catch (error) { return { ok: false, message: `读取配置失败：${error.message}` }; }
});

ipcMain.handle('settings-save', (event, snapshot, closeAfterSave = false) => {
  try {
    checkSettingsSender(event);
    if (!rendererSettingsLoaded || savedSettings === null) throw new Error('配置尚未读取，不能以默认值覆盖原配置');
    if (typeof closeAfterSave !== 'boolean') throw new Error('关闭标记必须为布尔值');
    if (closeAfterSave && !settingsClosePending) throw new Error('当前没有待完成的窗口关闭请求');
    const result = writeSettings(settingsFile, snapshot, savedSettings);
    savedSettings = result.settings;
    if (closeAfterSave) {
      settingsCloseAllowed = true;
      settingsClosePending = false;
      // 先回复落盘结果，再继续原有窗口关闭流程。
      setTimeout(() => { if (mainWindow && !mainWindow.isDestroyed()) mainWindow.close(); }, 0);
    }
    return { ok: true, ...result, path: settingsFile };
  } catch (error) {
    settingsClosePending = false;
    return { ok: false, message: `保存配置失败：${error.message}` };
  }
});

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
  mainWindow = window;
  rendererSettingsLoaded = false;
  settingsCloseAllowed = false;
  settingsClosePending = false;
  window.on('close', (event) => {
    // 页面还未读取配置或已崩溃时直接退出，保留磁盘旧配置。
    if (settingsCloseAllowed || !rendererSettingsLoaded || window.webContents.isDestroyed()) return;
    event.preventDefault();
    if (settingsClosePending) return;
    settingsClosePending = true;
    window.webContents.send('settings-flush-request');
  });
  window.webContents.on('did-start-loading', () => { rendererSettingsLoaded = false; });
  window.webContents.on('render-process-gone', () => {
    const wasClosing = settingsClosePending;
    rendererSettingsLoaded = false;
    settingsClosePending = false;
    if (wasClosing) window.close();
  });
  window.on('closed', () => {
    if (mainWindow === window) mainWindow = null;
    rendererSettingsLoaded = false;
    settingsClosePending = false;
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
  // 旧导出没有后端字段时保持兼容；自实现后端没有上游提交号，允许空版本号。
  if (meta.backend_id !== undefined) {
    if (!['local', 'grid_map', 'csf'].includes(meta.backend_id)) {
      throw new Error('地图后端元数据 backend_id 无效，请重新构建地图');
    }
    if (typeof meta.backend_label !== 'string' || !meta.backend_label.trim() || meta.backend_label.length > 128) {
      throw new Error('地图后端元数据 backend_label 无效，请重新构建地图');
    }
    const revision = meta.backend_revision;
    if (revision !== undefined && (typeof revision !== 'string' || revision.length > 128 ||
        (revision.length > 0 && !/^[0-9a-f]{40}$/.test(revision)))) {
      throw new Error('地图后端元数据 backend_revision 无效，请重新构建地图');
    }
    if (meta.backend_id !== 'local' && (typeof revision !== 'string' || !/^[0-9a-f]{40}$/.test(revision))) {
      throw new Error('开源地图后端缺少可追溯版本，请重新构建地图');
    }
  }
  const result = JSON.parse(fs.readFileSync(path.join(exportDir, 'path.json'), 'utf8'));
  const points = result.points || [];
  // 会话规划只改写 path.json；地图元信息中的初次路径统计可能已经过期。
  meta.path_count = points.length;
  meta.path_length = points.reduce((sum, p, i) =>
    sum + (i ? Math.hypot(p.x - points[i - 1].x, p.y - points[i - 1].y) : 0), 0);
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
  const ceilingKnownPath = path.join(exportDir, 'ceiling_known.raw');
  const ceilingKnown = fs.existsSync(ceilingKnownPath) ? fs.readFileSync(ceilingKnownPath) : null;
  const completionKindPath = path.join(exportDir, 'completion_kind.raw');
  const completionKind = fs.existsSync(completionKindPath) ? fs.readFileSync(completionKindPath) : null;
  const completionPath = path.join(exportDir, 'ground_completion.json');
  const groundCompletions = fs.existsSync(completionPath)
    ? JSON.parse(fs.readFileSync(completionPath, 'utf8')) : [];
  const size = meta.rows * meta.cols;
  if (meta.schema_version !== 2 || !Number.isSafeInteger(meta.rows) ||
      !Number.isSafeInteger(meta.cols) || !Number.isSafeInteger(size) || size <= 0 ||
      region.length !== size || baseRegion.length !== size || lethal.length !== size ||
      inflated.length !== size || meta.ground_z?.length !== size ||
      meta.ceiling_z?.length !== size || meta.cost?.length !== size ||
      (meta.reference_ground_z !== undefined && meta.reference_ground_z.length !== size) ||
      (exportedLayerMask !== null && exportedLayerMask.length !== size) ||
      (exportedUnclassified !== null && exportedUnclassified.length !== size) ||
      (exportedOccupied !== null && exportedOccupied.length !== size) ||
      (ceilingKnown !== null && ceilingKnown.length !== size) ||
      (completionKind !== null && completionKind.length !== size)) {
    throw new Error('地图版本或图层长度不一致，请重新构建并运行 C++ 程序');
  }
  if (!Array.isArray(groundCompletions) || groundCompletions.length > size ||
      (completionKind !== null) !== fs.existsSync(completionPath)) {
    throw new Error('地面补全来源文件不一致，请重新构建地图');
  }
  const completed = new Set();
  for (const record of groundCompletions) {
    const i = record?.index;
    if (!Number.isInteger(i) || i < 0 || i >= size || completed.has(i) ||
        ![1, 2].includes(record.kind) || completionKind?.[i] !== record.kind ||
        !Number.isFinite(meta.ground_z[i]) || ![3, 4].includes(ceilingKnown?.[i]) ||
        record.clearance_inferred !== true || record.original_ground_z !== null ||
        record.original_ceiling_z !== null || !Array.isArray(record.source_cells) ||
        !record.source_cells.length || record.source_cells.some(cell =>
          !Number.isInteger(cell) || cell < 0 || cell >= size)) {
      throw new Error('地面补全记录或推断净空状态无效，请重新构建地图');
    }
    completed.add(i);
  }
  if (completionKind?.some((kind, i) => kind !== 0 && (!completed.has(i) || ![1, 2].includes(kind)))) {
    throw new Error('地面补全标记缺少对应来源记录，请重新构建地图');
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
      path: points,
      rows: meta.rows,
      cols: meta.cols,
      region: Array.from(region),
      baseRegion: Array.from(baseRegion),
      lethal: Array.from(lethal),
      inflated: Array.from(inflated),
      layerMask: Array.from(layerMask),
      unclassified: Array.from(unclassified),
      occupied: Array.from(occupied),
      ceilingKnown: ceilingKnown ? Array.from(ceilingKnown) : null,
      completionKind: completionKind ? Array.from(completionKind) : null,
      groundCompletions,
      result,
    },
    stages: {
      raw: parseXyz(path.join(exportDir, 'stage_raw.xyz')),
      voxel: parseXyz(path.join(exportDir, 'stage_voxel.xyz')),
      filtered: parseXyz(path.join(exportDir, 'stage_filtered.xyz')),
      rejected: parseXyz(path.join(exportDir, 'stage_rejected.xyz')),
      terrain: parseXyz(path.join(exportDir, 'stage_terrain.xyz')),
      ground: parseXyz(path.join(exportDir, 'stage_ground.xyz')),
      candidates: parseXyz(path.join(exportDir, 'stage_candidates.xyz')),
      obstacles: parseXyz(path.join(exportDir, 'stage_obstacles.xyz')),
      relative: parseXyz(path.join(exportDir, 'stage_relative.xyz')),
    },
  };
}

// 原生算法输出不含车辆代价地图的栅格与路径文件，只读取其独立元数据。
function readNativeExport(exportDir) {
  const meta = JSON.parse(fs.readFileSync(path.join(exportDir, 'native_meta.json'), 'utf8'));
  if (!meta || typeof meta !== 'object' || meta.schema_version !== 1 || meta.mode !== 'native_output' ||
      !['grid_map', 'csf'].includes(meta.backend_id) ||
      typeof meta.backend_label !== 'string' || !meta.backend_label.trim() ||
      typeof meta.backend_revision !== 'string' || !/^[0-9a-f]{40}$/.test(meta.backend_revision)) {
    throw new Error('原生算法输出元数据无效，请重新运行原生输出');
  }
  const expectedStages = meta.backend_id === 'grid_map'
    ? ['raw', 'terrain']
    : ['raw', 'terrain', 'segmentation', 'ground', 'obstacles'];
  if (!Array.isArray(meta.stages) || meta.stages.length !== expectedStages.length ||
      meta.stages.some((stage, index) => stage !== expectedStages[index])) {
    throw new Error('原生算法输出阶段清单无效，请重新运行原生输出');
  }
  if (!meta.parameters || typeof meta.parameters !== 'object' || Array.isArray(meta.parameters)) {
    throw new Error('原生算法输出后端参数无效，请重新运行原生输出');
  }
  return {
    // 渲染层沿用后端参数摘要字段，但源数据始终保留 native_meta 的 parameters。
    meta: { ...meta, backend_parameters: meta.parameters },
    stages: expectedStages,
  };
}

let running = false;
let lastExport = null;
let activeViewer = null;
let viewerGeneration = 0;
let navigationSequence = 0;

function isActiveViewer(viewer) {
  return !!viewer && activeViewer === viewer && !viewer.closed;
}

function rejectNavigation(viewer, reason) {
  if (!viewer.navAck) return;
  const ack = viewer.navAck;
  viewer.navAck = null;
  clearTimeout(ack.timeout);
  ack.reject(new Error(reason));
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
  rejectNavigation(viewer, '地图会话已关闭');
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
          generation: viewer.generation,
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
        ack.resolve({ ok: true, sequence, generation: viewer.generation });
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
  const stages = new Set(['raw', 'voxel', 'filtered', 'rejected', 'patches', 'terrain',
                          'segmentation', 'relative', 'ground', 'ground_completion', 'obstacles', 'costmap', 'top']);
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

function vehicleValues(options) {
  const values = String(options.vehicle || '2,1,1.5,0.5').split(',').map((v) => v.trim());
  if (values.length !== 4) throw new Error('车辆参数应为长、宽、高、顶部余量');
  return values.map((v, i) => boundedNumber(v, ['车长', '车宽', '车高', '顶部余量'][i], i === 3 ? 0 : 0.001, 100));
}

// 仅对影响代价地图的参数和源文件身份建立签名；点位、转弯参数不触发重建。
function mapSignature(options) {
  const [length, width, height, headroom] = vehicleValues(options);
  const pcd = path.resolve(String(options.pcd || ''));
  let source = null;
  try { const stat = fs.statSync(pcd); source = [stat.size, stat.mtimeMs]; } catch (_) { /* CLI 将报告文件读取失败。 */ }
  const backend = options.groundBackend === undefined ? 'local' : options.groundBackend;
  if (!['local', 'grid_map', 'csf'].includes(backend)) throw new Error('未知地面后端');
  const number = (key, fallback, minimum = 0, integer = false) => {
    const raw = options[key];
    const value = raw === undefined || raw === '' ? fallback : Number(raw);
    if (!Number.isFinite(value) || value < minimum || (integer && !Number.isInteger(value))) {
      throw new Error(`建图参数 ${key} 无效`);
    }
    return value;
  };
  const values = [
    number('resolution', .2, .001), number('voxel', 0), number('groundVoxel', 6, .001),
    number('groundInlier', .12, .001), number('groundClassify', .06, .001),
    number('noiseRadius', .35, .001), number('noiseNeighbors', 3, 1, true),
    number('supportRadius', .35), number('obstacleGroundRadius', 3, .001), number('maxStep', .2),
    number('minInlierRatio', .5), number('minCoverageRatio', .2), number('groundClusterTolerance', .4, .001),
    number('gridClusterTolerance', .15, .001), number('gridMinClusterPoints', 2, 1, true),
    number('csfResolution', .5, .001), number('csfThreshold', .12, .001),
    number('csfRigidness', 2, 1, true), number('csfIterations', 500, 1, true),
  ];
  if (options.csfSlopeSmoothing !== undefined && typeof options.csfSlopeSmoothing !== 'boolean') {
    throw new Error('CSF 坡面后处理必须为布尔值');
  }
  return JSON.stringify([pcd.toLowerCase(), source, backend, values,
    options.csfSlopeSmoothing !== false, String(options.roi || '').replace(/\s/g, ''),
    height, headroom, !!options.terrainLimits, !!options.inflate, options.groundCompletion !== false,
    options.inflate ? [length, width, Number(options.margin ?? .2)] : null]);
}

function navigationArguments(options, mode) {
  const [length, width] = vehicleValues(options);
  const margin = boundedNumber(String(options.margin ?? .2), '安全余量', 0, 10);
  const radius = boundedNumber(String(options.radius || 4), '转弯半径', .001, 1000);
  const planner = options.planner || 'hybrid';
  if (!['hybrid', 'grid'].includes(planner)) throw new Error('未知规划器');
  if (options.via !== undefined && !Array.isArray(options.via)) throw new Error('中间点应为坐标列表');
  if (mode === 'plan' && (!options.start || !options.goal)) throw new Error('手动规划需要起点和终点');
  const coordinates = [options.start, ...(options.via || []), options.goal].filter((v) => v !== undefined && v !== '');
  if (coordinates.length < (mode === 'plan' ? 2 : 1) || coordinates.length > 256) {
    throw new Error('路径点数量超出范围（预检至少1点，规划至少2点，最多256点）');
  }
  const points = coordinates.map((text) => {
    if (typeof text !== 'string') throw new Error('路径点必须使用 x,y 或 x,y,yaw');
    const values = text.split(',').map((v) => v.trim());
    if (values.length < 2 || values.length > 3) throw new Error('路径点必须使用 x,y 或 x,y,yaw');
    return [boundedNumber(values[0], '路径点 X', -1e6, 1e6),
      boundedNumber(values[1], '路径点 Y', -1e6, 1e6),
      values.length === 3 ? boundedNumber(values[2], '车头朝向', -1e6, 1e6) : 'auto'].join(' ');
  });
  return { count: points.length, text: [length, width, margin, radius, planner,
    options.allowReverse ? 1 : 0, options.noSmooth ? 0 : 1, points.length, ...points].join(' ') };
}

function queueNavigation(viewer, mode, args) {
  const execute = async () => {
    if (!isActiveViewer(viewer) || !viewer.ready) throw new Error('地图会话已失效，请重新构建');
    await viewer.initialFramePromise;
    if (!isActiveViewer(viewer)) throw new Error('地图会话已关闭');
    return new Promise((resolve, reject) => {
      const id = ++navigationSequence;
      const timeout = setTimeout(() => {
        rejectNavigation(viewer, '等待原生规划响应超时，请重新构建地图');
        closeViewer(viewer);
      }, mode === 'check' ? 15000 : Math.max(30000, args.count * 7000));
      viewer.navAck = { id, resolve, reject, timeout };
      try {
        viewer.child.stdin.write(`${mode} ${id} ${args.text}\n`, (error) => {
          if (error) rejectNavigation(viewer, `发送规划请求失败：${error.message}`);
        });
      } catch (error) { rejectNavigation(viewer, `发送规划请求失败：${error.message}`); }
    });
  };
  const queued = viewer.commandTail.then(execute, execute);
  viewer.commandTail = queued.catch(() => {});
  return queued;
}

ipcMain.handle('check-waypoints', async (event, options) => {
  try {
    if (!options || typeof options !== 'object') throw new Error('预检参数无效');
    const viewer = activeViewer;
    if (!isActiveViewer(viewer) || !viewer.ready || viewer.sender !== event.sender ||
        viewer.mapSignature !== mapSignature(options)) {
      return { ok: false, requiresRebuild: true, message: '当前参数或地图已改变，请重新构建代价地图后预检' };
    }
    if (!viewer.navSupported) return { ok: false, requiresRebuild: true, message: '请重新编译原生程序并构建地图，以启用车辆预检' };
    if (running) return { ok: false, message: '正在规划，请等待完成后预检' };
    return await queueNavigation(viewer, 'check', navigationArguments(options, 'check'));
  } catch (error) { return { ok: false, message: error.message }; }
});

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
  const current = activeViewer;
  if (!nativeOutput && !options.costmapOnly && !options.autoGoals && !options.inspect &&
      options.start && options.goal && isActiveViewer(current) && current.ready &&
      current.navSupported && current.sender === event.sender && current.mapSignature === signature) {
    running = true;
    try {
      const args = navigationArguments(options, 'plan');
      relayLog(event.sender, '复用已构建代价地图，正在检查车辆位姿并规划路径…\n');
      const result = await queueNavigation(current, 'plan', args);
      if (!result.ok) throw new Error(result.message || '原生规划请求失败');
      const payload = current.exported.payload;
      payload.result = result;
      payload.path = result.points || [];
      payload.meta.path_count = payload.path.length;
      payload.meta.path_length = payload.path.reduce((sum, p, i, all) =>
        sum + (i ? Math.hypot(p.x - all[i - 1].x, p.y - all[i - 1].y) : 0), 0);
      relayLog(event.sender, `${result.message}；规划耗时 ${result.elapsed_ms ?? '未知'} ms（未重建地图）\n`);
      return { ok: !!result.success, payload, stages: current.exported.stages,
        exportDir: current.exportDir, reusedMap: true };
    } catch (error) {
      relayLog(event.sender, `规划失败：${error.message}\n`);
      return { ok: false, log: error.message, reusedMap: true };
    } finally { running = false; }
  }
  const executable = cliPath();
  if (!fs.existsSync(executable)) return { ok: false, log: `CLI 不存在: ${executable}` };

  closeActiveViewer();
  lastExport = null;
  const exportDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcdnav-'));
  const embeddedView = nativeOutput || options.embeddedView === true || options.debugVtk === true;
  const groundBackend = options.groundBackend === undefined ? 'local' : options.groundBackend;
  const argv = nativeOutput
    ? ['--native-output', '--ground-backend', groundBackend, '--pcd', options.pcd,
      '--export-dir', exportDir, '--embedded-view']
    : ['--pcd', options.pcd, '--export-dir', exportDir,
      '--save-png', path.join(exportDir, 'costmap.png')];
  if (!nativeOutput) {
    if (embeddedView) argv.push('--embedded-view');
    argv.push('--ground-backend', groundBackend);
    if (options.resolution) argv.push('--resolution', String(options.resolution));
    if (options.voxel) argv.push('--voxel', String(options.voxel));
    if (options.terrainLimits) argv.push('--terrain-limits');
    if (options.groundCompletion === false) argv.push('--no-ground-completion');
    if (options.obstacleGroundRadius) argv.push('--obstacle-ground-radius', String(options.obstacleGroundRadius));
    if (options.noiseRadius) argv.push('--noise-radius', String(options.noiseRadius));
    if (options.noiseNeighbors) argv.push('--noise-min-neighbors', String(options.noiseNeighbors));
    if (options.groundClassify) argv.push('--ground-classify', String(options.groundClassify));
    if (options.minInlierRatio) argv.push('--min-inlier-ratio', String(options.minInlierRatio));
    if (options.minCoverageRatio) argv.push('--min-coverage-ratio', String(options.minCoverageRatio));
    if (options.groundClusterTolerance) argv.push('--ground-cluster-tolerance', String(options.groundClusterTolerance));
    if (groundBackend === 'grid_map') {
      if (options.gridClusterTolerance) argv.push('--grid-cluster-tolerance', String(options.gridClusterTolerance));
      if (options.gridMinClusterPoints) argv.push('--grid-min-cluster-points', String(options.gridMinClusterPoints));
    }
    if (groundBackend === 'csf') {
      if (options.csfResolution) argv.push('--csf-resolution', String(options.csfResolution));
      if (options.csfThreshold) argv.push('--csf-threshold', String(options.csfThreshold));
      if (options.csfRigidness) argv.push('--csf-rigidness', String(options.csfRigidness));
      if (options.csfIterations) argv.push('--csf-iterations', String(options.csfIterations));
      if (options.csfSlopeSmoothing === false) argv.push('--csf-no-slope-smoothing');
    }
    if (options.start) argv.push('--start', options.start);
    if (options.goal) argv.push('--goal', options.goal);
    if (options.vehicle) argv.push('--vehicle', options.vehicle);
    if (options.groundVoxel) argv.push('--ground-voxel', String(options.groundVoxel));
    if (options.groundInlier) argv.push('--ground-inlier', String(options.groundInlier));
    if (options.supportRadius) argv.push('--support-radius', String(options.supportRadius));
    if (options.maxStep) argv.push('--max-step', String(options.maxStep));
    if (options.radius) argv.push('--min-turn-radius', String(options.radius));
    if (options.margin !== undefined && options.margin !== '') argv.push('--safety-margin', String(options.margin));
    if (options.planner) argv.push('--planner', options.planner);
    if (options.allowReverse) argv.push('--allow-reverse');
    if (options.noSmooth) argv.push('--no-smooth');
    if (options.inflate) argv.push('--inflate');
    if (options.autoGoals) argv.push('--auto-goals');
    if (options.costmapOnly) argv.push('--costmap-only');
    for (const via of options.via || []) argv.push('--via', String(via));
    if (options.inspect) argv.push('--inspect', options.inspect);
    if (options.roi) argv.push('--roi', options.roi);
  }

  const env = { ...process.env };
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
        navAck: null,
        navSupported: false,
        nativeOutput,
        nativeReady: false,
        vtkReady: false,
        mapSignature: signature,
        exported: null,
        native: null,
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
          viewer.exported = exported;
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
      const activateNativeViewer = () => {
        if (!isActiveViewer(viewer) || viewer.ready || !viewer.nativeReady || !viewer.vtkReady) return;
        viewer.ready = true;
        try {
          const native = readNativeExport(exportDir);
          viewer.native = native;
          viewer.payloadReady = true;
          if (fs.existsSync(path.join(exportDir, 'vtk_frame.png'))) lastExport = exportDir;
          settle({ ok: true, code: null, log, exportDir, nativeOutput: true,
            nativeMeta: native.meta, nativeStages: native.stages, payload: null, stages: null });
          void publishLatestFrame(viewer);
        } catch (error) {
          appendLog(`\n[原生输出读取失败] ${error}`);
          closeViewer(viewer);
          settle({ ok: false, log, exportDir, nativeOutput: true, payload: null, stages: null });
        }
      };
      const handleOutputLine = (line) => {
        if (line === '@@NAV_READY 1') {
          if (viewer.nativeOutput) appendLog('[协议错误] 原生算法输出不应启用车辆规划\n');
          else viewer.navSupported = true;
          return;
        }
        const navigation = /^@@NAV_RESULT (\d+) (.*)$/.exec(line);
        if (navigation) {
          const ack = viewer.navAck;
          if (isActiveViewer(viewer) && ack && ack.id === Number(navigation[1])) {
            try {
              const result = JSON.parse(navigation[2]);
              if (!result || typeof result !== 'object' || typeof result.ok !== 'boolean') {
                throw new Error('原生规划响应格式无效');
              }
              viewer.navAck = null;
              clearTimeout(ack.timeout);
              ack.resolve(result);
            } catch (error) { rejectNavigation(viewer, `原生规划响应无效：${error.message}`); }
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
      child.on('close', (code, signal) => {
        if (!viewer.closed && code !== 0) {
          const exit = code == null ? `信号 ${signal || '未知'}` : `${code}（0x${(code >>> 0).toString(16).toUpperCase()}）`;
          const reason = (code >>> 0) === 0xC0000135 ? '：缺少依赖 DLL，请检查 PCL/OpenNI2 运行库路径' : '';
          appendLog(`[原生程序退出] ${exit}${reason}\n`);
        }
        if (embeddedView) {
          if (activeViewer === viewer) activeViewer = null;
          if (!viewer.closed) {
            viewer.closed = true;
            rejectInitialFrame(viewer, '嵌入式 VTK 进程已退出');
            rejectFrameAck(viewer, '嵌入式 VTK 进程已退出');
            rejectNavigation(viewer, '原生地图进程已退出，请重新构建');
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
// 配置保存失败会取消关闭，不能提前销毁仍在使用的原生地图会话。
app.on('will-quit', () => closeActiveViewer());
