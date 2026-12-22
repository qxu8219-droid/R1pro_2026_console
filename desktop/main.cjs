const {app, BrowserWindow, dialog, ipcMain, Menu} = require('electron')
const path = require('node:path')
const {RobotSession} = require('./transport.cjs')
const {loadRobotConfig, saveRobotLogin} = require('./config.cjs')
let win, session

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
function readConfig() {
  return loadRobotConfig(app.getPath('userData'), app.isPackaged ? null : app.getAppPath())
}
ipcMain.handle('robot-defaults', e => {
  if (!valid(e)) return null
  const {host, username, pin, error} = readConfig()
  return {host:host || '', username:username || '', remember:!pin || !!host, bound:!!pin, error}
})
ipcMain.on('connect', (e, options) => {
  if (!valid(e) || session || !options) return
  const robot = readConfig()
  if (robot.error) return send({type:'closed', reason:robot.error})
  const s = new RobotSession(msg => {
    if (s === session) send(msg)
  }, reason => {
    if (s !== session) return
    session = null
    send({type:'closed', reason:reason || ''})
  }, robot.pin, {
    async confirm(host, pin, signal) {
      const {response} = await dialog.showMessageBox(win, {
        type:'warning', title:'首次绑定机器人', message:`请核对 ${host}:22 的 SSH 主机指纹`,
        detail:`Ed25519 · SHA-256\n${pin}\n\n请在机器人本机查看指纹，或通过可信渠道向管理员独立核实。逐字符比对，完全一致才继续。无法核实时请取消。`,
        buttons:['取消', '已核对一致，继续登录'], defaultId:0, cancelId:0, noLink:true, signal,
      })
      if (signal.aborted || response !== 1) return false
      // Another window may have bound a robot while the prompt was open.
      if (readConfig().pin !== null) throw Error('设备配置已更改')
      return true
    },
    onLogin(login) {
      const current = readConfig()
      if (current.pin !== robot.pin || current.profile !== robot.profile || current.development !== robot.development)
        throw Error('设备配置已更改')
      saveRobotLogin(app.getPath('userData'), current, login)
    },
  })
  session = s
  s.start(options)
})
ipcMain.on('disconnect', e => { if (valid(e)) disconnect() })
ipcMain.on('command', (e, cmd) => { if (valid(e)) session?.write(cmd) })
ipcMain.handle('camera', (e,id) => valid(e) ? session?.camera(id) : null)
ipcMain.handle('model', e => valid(e) ? session?.model() : null)
app.whenReady().then(() => {
  if (process.platform !== 'darwin') Menu.setApplicationMenu(null)
  createWindow()
  app.on('activate', () => { if (!BrowserWindow.getAllWindows().length) createWindow() })
})
app.on('window-all-closed', () => { if (process.platform !== 'darwin') app.quit() })
