const {contextBridge,ipcRenderer} = require('electron')
contextBridge.exposeInMainWorld('robot', {
  defaults: () => ipcRenderer.invoke('robot-defaults'),
  connect: options => ipcRenderer.send('connect',options),
  disconnect: () => ipcRenderer.send('disconnect'),
  command: cmd => ipcRenderer.send('command',cmd),
  camera: id => ipcRenderer.invoke('camera',id),
  cameraGrid: active => ipcRenderer.invoke('camera-grid',active),
  snapshot: id => ipcRenderer.invoke('snapshot',id),
  measure: (id,camera,u,v) => ipcRenderer.invoke('measure',id,camera,u,v),
  releaseSnapshot: id => ipcRenderer.send('release-snapshot',id),
  model: () => ipcRenderer.invoke('model'),
  listen: fn => {
    const relay = (_, msg) => fn(msg)
    ipcRenderer.on('robot',relay)
    return () => ipcRenderer.removeListener('robot',relay)
  }
})
