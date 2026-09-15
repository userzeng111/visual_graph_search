const { contextBridge, ipcRenderer } = require('electron');

contextBridge.exposeInMainWorld('pcdnav', {
  pickPcd: () => ipcRenderer.invoke('pick-pcd'),
  runPipeline: (opts) => ipcRenderer.invoke('run-pipeline', opts),
});
