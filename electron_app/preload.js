const { contextBridge, ipcRenderer } = require('electron');

contextBridge.exposeInMainWorld('pcdnav', {
  getSettings: () => ipcRenderer.invoke('settings-get'),
  saveSettings: (snapshot, closeAfterSave = false) => ipcRenderer.invoke('settings-save', snapshot, closeAfterSave),
  onSettingsFlush: (callback) => ipcRenderer.on('settings-flush-request', () => callback()),
  pickPcd: () => ipcRenderer.invoke('pick-pcd'),
  runPipeline: (options) => ipcRenderer.invoke('run-pipeline', options),
  checkWaypoints: (options) => ipcRenderer.invoke('check-waypoints', options),
  saveMap: () => ipcRenderer.invoke('save-map'),
  vtkCommand: (commandString) => ipcRenderer.invoke('vtk-command', commandString),
  onVtkFrame: (callback) => ipcRenderer.on('vtk-frame', (_event, payload) => callback(payload)),
  onLog: (callback) => ipcRenderer.on('pipeline-log', (_event, text) => callback(text)),
});
