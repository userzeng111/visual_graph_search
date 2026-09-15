const { app, BrowserWindow, ipcMain, dialog } = require('electron');
const path = require('path');
const { spawn } = require('child_process');
const fs = require('fs');
const os = require('os');

function cliPath() {
  if (process.env.PCDNAV_CLI) return process.env.PCDNAV_CLI;
  const cands = [
    path.join(__dirname, '..', 'native_nav', 'build', 'bin', 'Release', 'pcdnav_cli.exe'),
    path.join(__dirname, '..', 'native_nav', 'build', 'bin', 'pcdnav_cli.exe'),
  ];
  for (const p of cands) if (fs.existsSync(p)) return p;
  return cands[0];
}

function createWindow() {
  const win = new BrowserWindow({
    width: 1400,
    height: 920,
    webPreferences: {
      preload: path.join(__dirname, 'preload.js'),
      contextIsolation: true,
      nodeIntegration: false,
    },
  });
  win.loadFile('index.html');
}

app.whenReady().then(createWindow);
app.on('window-all-closed', () => {
  if (process.platform !== 'darwin') app.quit();
});

ipcMain.handle('pick-pcd', async () => {
  const r = await dialog.showOpenDialog({
    properties: ['openFile'],
    filters: [{ name: 'PCD', extensions: ['pcd'] }],
  });
  return r.canceled ? null : r.filePaths[0];
});

function parseXyz(file, maxPts = 120000) {
  if (!fs.existsSync(file)) return null;
  const txt = fs.readFileSync(file, 'utf8');
  const lines = txt.split(/\r?\n/);
  const step = Math.max(1, Math.floor(lines.length / maxPts));
  const xs = [], ys = [], zs = [];
  for (let i = 0; i < lines.length; i += step) {
    const p = lines[i].trim().split(/\s+/);
    if (p.length < 3) continue;
    xs.push(+p[0]); ys.push(+p[1]); zs.push(+p[2]);
  }
  return { xs, ys, zs };
}

ipcMain.handle('run-pipeline', async (_e, opts) => {
  const exe = cliPath();
  if (!fs.existsSync(exe)) {
    return { ok: false, log: `CLI 不存在: ${exe}` };
  }
  const exportDir = path.join(os.tmpdir(), 'pcdnav_export');
  fs.rmSync(exportDir, { recursive: true, force: true });
  fs.mkdirSync(exportDir, { recursive: true });

  const argv = ['--pcd', opts.pcd, '--export-dir', exportDir];
  // 弹窗式 VTK 仅在显式要求时；默认分离页内显示
  if (opts.debugVtk) argv.push('--debug-vtk');
  if (opts.resolution) argv.push('--resolution', String(opts.resolution));
  if (opts.voxel) argv.push('--voxel', String(opts.voxel));
  if (opts.start) argv.push('--start', opts.start);
  if (opts.goal) argv.push('--goal', opts.goal);
  if (opts.vehicle) argv.push('--vehicle', opts.vehicle);

  const env = Object.assign({}, process.env);
  env.PATH = [
    'D:\\DevTools\\PCL 1.12.1\\bin',
    'D:\\DevTools\\PCL 1.12.1\\3rdParty\\VTK\\bin',
    'D:\\DevTools\\PCL 1.12.1\\3rdParty\\Boost\\bin',
    env.PATH || '',
  ].join(';');

  return await new Promise((resolve) => {
    const child = spawn(exe, argv, { windowsHide: true, env });
    let log = '';
    child.stdout.on('data', (d) => { log += d.toString(); });
    child.stderr.on('data', (d) => { log += d.toString(); });
    child.on('close', (code) => {
      let payload = null;
      let stages = null;
      try {
        const meta = JSON.parse(fs.readFileSync(path.join(exportDir, 'meta.json'), 'utf8'));
        const pth = JSON.parse(fs.readFileSync(path.join(exportDir, 'path.json'), 'utf8'));
        const region = fs.readFileSync(path.join(exportDir, 'region.raw'));
        payload = {
          meta,
          path: pth.points || [],
          rows: meta.rows,
          cols: meta.cols,
          region: Array.from(region),
        };
        stages = {
          raw: parseXyz(path.join(exportDir, 'stage_raw.xyz')),
          voxel: parseXyz(path.join(exportDir, 'stage_voxel.xyz')),
          ground: parseXyz(path.join(exportDir, 'stage_ground.xyz')),
          zeroed: parseXyz(path.join(exportDir, 'stage_zeroed.xyz')),
          band: parseXyz(path.join(exportDir, 'stage_band.xyz')),
        };
      } catch (err) {
        log += `\n[导出读取失败] ${err}`;
      }
      resolve({ ok: code === 0, code, log, exportDir, payload, stages });
    });
    child.on('error', (err) => resolve({ ok: false, log: String(err) }));
  });
});
