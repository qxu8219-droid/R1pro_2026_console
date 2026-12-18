const {app, BrowserWindow, ipcMain, Menu, powerMonitor} = require('electron')
const path = require('node:path')
const {RobotSession} = require('./transport.cjs')
const {loadRobotConfig} = require('./config.cjs')
let win, session, robot, screenLocked = false

function disconnect(reason) { session?.close(reason) }
function isForeground() {
  // Some desktops report a locked screen without a lock-screen event.
  return !screenLocked && !!win && !win.isDestroyed() && win.isFocused() &&
    win.isVisible() && !win.isMinimized() && powerMonitor.getSystemIdleState(1) !== 'locked'
}
function stop(message) {
  if (!session?.enabled && !session?.arming) return
  if (session.write({op:'stop'})) send({type:'event', level:'warn', code:'native_stop', message})
}
function pause(message) {
  if (session?.arming) return stop(message || '暂停期间取消使能')
  if (session?.write({op:'pause'}) && message) {
    send({type:'event', level:'warn', code:'native_pause', message})
  }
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
  wc.on('unresponsive', () => disconnect('界面无响应，已断开'))
  wc.on('did-start-loading', () => disconnect())
  wc.on('before-input-event', (_, event) => {
    if (event.type === 'keyDown' && event.key === 'Escape') stop('按下 Esc')
  })
  win.on('blur', () => pause('窗口失焦'))
  win.on('hide', () => pause('窗口已隐藏'))
  win.on('minimize', () => pause('窗口已最小化'))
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
    if (s !== session) return
    send(msg)
    if (msg.type === 'status' && msg.enabled && !msg.data.state?.control_paused && !isForeground()) {
      pause('窗口未在前台或系统锁屏')
    }
  }, reason => {
    if (s !== session) return
    session = null
    send({type:'closed', reason:reason || ''})
  }, robot.pin, isForeground)
  session = s
  s.start(options)
})
ipcMain.on('disconnect', e => { if (valid(e)) disconnect() })
ipcMain.on('command', (e, cmd) => {
  if (!valid(e)) return
  if (cmd?.op === 'pause') return pause()
  session?.write(cmd)
})
ipcMain.handle('camera', (e,id) => valid(e) ? session?.camera(id) : null)
ipcMain.handle('model', e => valid(e) ? session?.model() : null)
app.whenReady().then(() => {
  robot = loadRobotConfig(app.getPath('userData'), app.isPackaged ? null : app.getAppPath())
  if (process.platform !== 'darwin') Menu.setApplicationMenu(null)
  powerMonitor.on('suspend', () => disconnect('电脑休眠，会话已关闭'))
  powerMonitor.on('lock-screen', () => { screenLocked = true; pause('系统锁屏') })
  powerMonitor.on('unlock-screen', () => { screenLocked = false })
  createWindow()
  app.on('activate', () => { if (!BrowserWindow.getAllWindows().length) createWindow() })
})
app.on('window-all-closed', () => { if (process.platform !== 'darwin') app.quit() })
