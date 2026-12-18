const {app, BrowserWindow, ipcMain, Menu} = require('electron')
const path = require('node:path')
const {RobotSession} = require('./transport.cjs')
const {loadRobotConfig,loadCalibration} = require('./config.cjs')
let win, session, robot, calibration

function disconnect(reason) { session?.close(reason) }
function stop(message) {
  // A desktop-level Escape, even when a control inside the page holds the focus.
  if (!session?.enabled) return
  if (session.write({op:'stop'})) send({type:'event', level:'warn', code:'native_stop', message})
}
function createWindow() {
  win = new BrowserWindow({
    title:'R1 Console', width:1450, height:925, minWidth:1050, minHeight:710,
    backgroundColor:'#f3f5f8', autoHideMenuBar:true, show:false,
    webPreferences:{preload:path.join(__dirname,'preload.cjs'), sandbox:true, contextIsolation:true,
      nodeIntegration:false, webSecurity:true, webviewTag:false},
  })
  const wc = win.webContents
  wc.setWindowOpenHandler(() => ({action:'deny'}))
  wc.on('will-navigate', event => event.preventDefault())
  wc.session.setPermissionRequestHandler((_wc, _permission, respond) => respond(false))
  wc.on('render-process-gone', () => disconnect('界面进程退出'))
  wc.on('did-start-loading', () => disconnect())
  wc.on('before-input-event', (_, event) => {
    if (event.type === 'keyDown' && event.key === 'Escape') stop('按下 Esc')
  })
  win.on('close', () => disconnect())
  win.once('ready-to-show', () => win.show())
  win.loadFile(path.join(__dirname, '../dist/index.html'))
}
function valid(e) {
  return !win?.isDestroyed() && e.sender === win.webContents && e.senderFrame === e.sender.mainFrame
}
function send(msg) {
  if (win && !win.isDestroyed() && !win.webContents.isDestroyed()) win.webContents.send('robot',msg)
}
ipcMain.handle('robot-defaults', e => valid(e) && robot ? {host:robot.host, username:robot.username} : null)
ipcMain.on('connect', (e, options) => {
  if (!valid(e) || session || !options) return
  if (!robot) return send({type:'closed', reason:'请先配置有效的 robot.json 并重启应用'})
  const s = new RobotSession(msg => {
    if (s === session) send(msg)
  }, reason => {
    if (s !== session) return
    session = null
    send({type:'closed', reason:reason || ''})
  }, robot.pin)
  session = s
  s.start(options)
})
ipcMain.on('disconnect', e => { if (valid(e)) disconnect() })
ipcMain.on('command', (e, cmd) => { if (valid(e)) session?.write(cmd) })
ipcMain.handle('camera', (e,id) => valid(e) ? session?.camera(id) : null)
ipcMain.handle('camera-grid', (e,active) => valid(e) && session ? session.cameraGrid(active) : {})
ipcMain.handle('snapshot', (e,id) => valid(e) && session ? session.snapshot(calibration,id) : {error:'请先连接机器人'})
ipcMain.handle('measure', (e,id,camera,u,v) => valid(e) && session ? session.measure(id,camera,u,v) : {error:'连接已断开'})
ipcMain.on('release-snapshot', (e,id) => { if (valid(e) && typeof id==='string') session?.releaseSnapshot(id) })
ipcMain.handle('model', e => valid(e) ? session?.model() : null)
app.whenReady().then(() => {
  const root = app.isPackaged ? null : app.getAppPath()
  robot = loadRobotConfig(app.getPath('userData'), root)
  if (robot) calibration = loadCalibration(app.getPath('userData'), root)
  if (process.platform !== 'darwin') Menu.setApplicationMenu(null)
  createWindow()
  app.on('activate', () => { if (!BrowserWindow.getAllWindows().length) createWindow() })
})
app.on('window-all-closed', () => { if (process.platform !== 'darwin') app.quit() })
