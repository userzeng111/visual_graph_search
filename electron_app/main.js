const { app, BrowserWindow, ipcMain, dialog } = require('electron');
const fs = require('fs');
const path = require('path');
const { readSettings, writeSettings } = require('./settings');
const { PcdNavigationService } = require('./services/pcd_navigation_service');

const navigation = new PcdNavigationService();
let mainWindow = null;
let savedSettings = null;
let settingsFile = null;
let rendererSettingsLoaded = false;
let settingsClosePending = false;
let settingsCloseAllowed = false;

function checkMainWindow(event) {
  if (!mainWindow || mainWindow.isDestroyed() || event.sender !== mainWindow.webContents ||
      event.senderFrame !== mainWindow.webContents.mainFrame) {
    throw new Error('只允许主窗口主页面执行此操作');
  }
  return String(event.sender.id);
}

function checkSettingsSender(event) {
  if (!mainWindow || mainWindow.isDestroyed() || event.sender !== mainWindow.webContents ||
      event.senderFrame !== mainWindow.webContents.mainFrame) {
    throw new Error('只允许主窗口读取或保存配置');
  }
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
  const windowSessionKey = String(window.webContents.id);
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
    navigation.closeSession(windowSessionKey);
    if (mainWindow === window) mainWindow = null;
    rendererSettingsLoaded = false;
    settingsClosePending = false;
  });
  window.loadFile(path.join(__dirname, 'index.html'));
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

ipcMain.handle('check-waypoints', async (event, options) => {
  try {
    const sessionKey = checkMainWindow(event);
    return await navigation.checkWaypoints(options, { sessionKey });
  } catch (error) { return { ok: false, message: error.message }; }
});

ipcMain.handle('pick-pcd', async (event) => {
  let sessionKey;
  try { sessionKey = checkMainWindow(event); }
  catch (_) { return null; }
  const selection = await dialog.showOpenDialog({
    properties: ['openFile'],
    filters: [{ name: 'PCD', extensions: ['pcd'] }],
  });
  if (selection.canceled) return null;
  navigation.resetMapSession(sessionKey);
  return selection.filePaths[0];
});

ipcMain.handle('save-map', async (event) => {
  try { checkMainWindow(event); } catch (_) { return null; }
  const source = navigation.latestMapImage();
  if (!source) return null;
  const selection = await dialog.showSaveDialog({
    defaultPath: '代价地图.png',
    filters: [{ name: 'PNG', extensions: ['png'] }],
  });
  if (selection.canceled) return null;
  fs.copyFileSync(source, selection.filePath);
  return selection.filePath;
});

ipcMain.handle('vtk-command', async (event, command) => {
  const sessionKey = checkMainWindow(event);
  return navigation.vtkCommand(command, { sessionKey });
});

ipcMain.handle('run-pipeline', async (event, options) => {
  let sessionKey;
  try { sessionKey = checkMainWindow(event); }
  catch (error) { return { ok: false, log: error.message }; }
  const send = (channel, payload) => {
    if (mainWindow && !mainWindow.isDestroyed() && event.sender === mainWindow.webContents &&
        !event.sender.isDestroyed()) event.sender.send(channel, payload);
  };
  return navigation.runPipeline(options, {
    sessionKey,
    onLog: (text) => send('pipeline-log', text),
    onFrame: (frame) => send('vtk-frame', frame),
  });
});

app.whenReady().then(createWindow);
app.on('window-all-closed', () => {
  navigation.closeActiveSession();
  if (process.platform !== 'darwin') app.quit();
});
// 配置保存失败会取消关闭，不能提前销毁仍在使用的原生地图会话。
app.on('will-quit', () => navigation.closeActiveSession());
