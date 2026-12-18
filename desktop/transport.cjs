const { Client } = require('ssh2')
const { createHash } = require('node:crypto')
const { readFileSync } = require('node:fs')
const { deflateSync } = require('node:zlib')
const path = require('node:path')
const { validLogin, validPin } = require('./config.cjs')

const MAX = 1024 * 1024
const {Measurement,cameras} = require('./measurement.cjs')
const directions = ['forward', 'back', 'left', 'right', 'turn_left', 'turn_right', 'stop']
function fingerprint(key) {
  return 'SHA256:' + createHash('sha256').update(key).digest('base64').replace(/=+$/, '')
}
function validateCommand(c) {
  if (!c || typeof c !== 'object') return false
  if (c.op === 'stop') return true
  if (c.op === 'arm') return true
  if (c.op === 'pulse') return directions.includes(c.dir) && [0.03, 0.06, 0.1].includes(c.speed)
  if (c.op === 'step') return ['forward','back','left','right'].includes(c.dir) &&
    Number.isInteger(c.mm) && c.mm >= 10 && c.mm <= 300 && [0.03,0.06,0.1].includes(c.speed)
  if (c.arm !== 'left' && c.arm !== 'right') return false
  if (c.op === 'ee') return ['x','y','z'].includes(c.axis) &&
    Number.isInteger(c.mm) && c.mm !== 0 && Math.abs(c.mm) <= 200 &&
    [7.5,15,30].includes(c.speed_mm_s)
  if (!Number.isInteger(c.delta)) return false
  if (c.op === 'grip') return [2, 5, 10].includes(Math.abs(c.delta))
  return c.op === 'jog' && [1, 2, 5].includes(Math.abs(c.delta)) &&
    Number.isInteger(c.joint) && c.joint >= 1 && c.joint <= 7
}

// Only these bundled programs are executable. No renderer data enters a shell.
function commandFor(name) {
  if (!['guard', 'model', 'camera', 'measure'].includes(name)) throw Error('无效程序')
  const files = name === 'guard' ? ['ros','sdk_model','kinematics','step','guard']
    : name === 'measure' ? ['sdk_model','kinematics','stereo','capture','measure']
    : name === 'model' ? ['sdk_model','model'] : ['camera']
  const source = files.map(f => readFileSync(path.join(__dirname, '../bridge', f + '.py'),'utf8')).join('\n')
  // Keep the combined guard well below the remote shell's single-argument
  // limit. The shell receives only the base64 alphabet, never Python source.
  const guard = name === 'guard'
  const code = (guard ? deflateSync(source) : Buffer.from(source)).toString('base64')
  const payload = `base64.b64decode('${code}')`
  const loader = guard ? `import base64,zlib;exec(compile(zlib.decompress(${payload}),'<r1-guard>','exec'))`
    : `import base64;exec(compile(${payload},'<r1-${name}>','exec'))`
  const ros = name !== 'model' ? [
    'source /opt/ros/humble/setup.bash >/dev/null',
    'source "$HOME/galaxea/sdk/setup.bash" >/dev/null',
    'export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=/opt/galaxea/find_server/super_client_profile.xml',
    'unset ROS_DISCOVERY_SERVER FASTDDS_DEFAULT_PROFILES_FILE',
  ] : []
  return [...ros, `exec /usr/bin/python3 -Bu -c "${loader}"`].join(' && ')
}
function parseModel(bytes) {
  const idx = bytes.indexOf(10)
  if (idx < 0 || idx > MAX) throw Error('模型头无效')
  const {urdf, sizes} = JSON.parse(bytes.toString('utf8', 0, idx))
  if (typeof urdf !== 'string' || urdf.length > 300000 || Object.keys(sizes).length > 80) throw Error('模型不兼容')
  const meshes = {}
  let off = idx+1
  for (const [name, len] of Object.entries(sizes)) {
    if (!/^[a-zA-Z_0-9]+\.STL$/.test(name) || !Number.isInteger(len) || len < 84 || len > 16*MAX) throw Error('网格无效')
    meshes[name] = new Uint8Array(bytes.subarray(off, off+len))
    off += len
  }
  if (off !== bytes.length) throw Error('模型不完整')
  return {urdf, meshes}
}

class RobotSession {
  constructor(send, done, trustedPin) {
    this.trustedPin = trustedPin
    this.send = send
    this.done = done
    this.client = new Client()
    this.closed = false
    this.stamp = -1
    this.enabled = false
  }
  start({host, username, password}) {
    if (!validPin(this.trustedPin)) return this.close('请先配置有效的 robot.json 并重启应用')
    if (!validLogin(host, username) || typeof password !== 'string' || !password.length || password.length > 1024)
      return this.close('请检查 IPv4 地址、用户名和密码')
    let mismatch = false
    this.client.once('ready', () => {
      if (this.closed) return
      this.client.setNoDelay(true)
      this.send({type:'event', level:'info', message:'SSH 已连接，正在读取本体反馈'})
      this.client.exec(commandFor('guard'), (err, stream) => {
        if (this.closed) return stream?.end()
        clearTimeout(this.timer)
        if (err) return this.close('无法启动机器人控制进程')
        this.stream = stream
        let buf = ''
        stream.setEncoding('utf8')
        stream.stderr.resume()
        stream.on('data', chunk => {
          buf += chunk
          if (buf.length > MAX) return this.close('反馈过大')
          let end
          while ((end = buf.indexOf('\n')) >= 0 && !this.closed) {
            const line = buf.slice(0, end)
            buf = buf.slice(end+1)
            try {
              const msg = JSON.parse(line)
              if (msg.type === 'status') {
                if (!Number.isSafeInteger(msg.stamp) || !msg.data?.ros || !msg.data?.feedback) throw Error()
                // An out-of-order frame cannot replace a newer reading.
                if (msg.stamp <= this.stamp) continue
                this.stamp = msg.stamp
                this.enabled = !!msg.enabled
                this.readOnly = msg.enabled===false && msg.data.state?.mode==='disarmed'
                if (!this.readOnly) {
                  this.stopCameraGrid()
                  this.releaseSnapshot()
                }
              } else if (msg.type !== 'event') continue
              this.send(msg)
            } catch { return this.close('反馈格式异常，请检查机器人服务') }
          }
        })
        stream.on('error', () => this.close('控制通道中断'))
        stream.on('close', () => this.close('远端进程退出，请检查 ROS 2 和星海图 SDK'))
      })
    }).on('error', err => {
      this.close(mismatch ? 'SSH 主机指纹不匹配，已拒绝连接。请核对机器人身份' :
        err.level === 'client-authentication' ? 'SSH 认证失败，请检查用户名和密码' : 'SSH 连接失败，请检查网络和机器人地址')
    }).on('close', () => this.close('SSH 已断开'))
    this.watch(16000)
    try {
      this.client.connect({host, port:22, username, password, algorithms:{serverHostKey:['ssh-ed25519']},
        readyTimeout:12000, keepaliveInterval:3000, keepaliveCountMax:2,
        hostVerifier: key => { mismatch = fingerprint(key) !== this.trustedPin; return !mismatch }})
    } catch { this.close('无法建立 SSH 连接') }
  }
  watch(ms) {
    clearTimeout(this.timer)
    this.timer = setTimeout(() => this.close('连接机器人超时，已关闭会话'), ms)
  }
  write(cmd) {
    // Commands are forwarded as issued. Feedback does not gate them.
    if (this.closed || !this.stream?.writable || !validateCommand(cmd)) return false
    if (cmd.op==='arm') {
      this.readOnly = false
      this.stopCameraGrid()
      this.releaseSnapshot()
    }
    return this.#transmit(cmd)
  }
  #transmit(cmd) {
    if (this.closed || !this.stream?.writable) return false
    if (!this.stream.write(JSON.stringify(cmd)+'\n')) {
      this.close('遥控通道拥堵，已断开')
      return false
    }
    return true
  }
  close(reason) {
    if (this.closed) return
    this.releaseSnapshot()
    this.stopCameraGrid()
    this.stopCamera()
    this.closed = true
    clearTimeout(this.timer)
    // Ending the session sends nothing to the robot. It keeps its last command.
    this.stream?.end()
    this.done(reason || '已断开连接')
    this.client.end()
  }
  async model() {
    if (!this.stream || this.closed || this.enabled || this.modelBusy) throw Error('请在只读状态下加载模型')
    this.modelBusy = true
    try {
      const bytes = await new Promise((resolve, reject) => {
        let size = 0, parts = [], channel, finished = false
        const timer = setTimeout(() => fail(), 45000)
        function fail() {
          if (finished) return
          finished = true
          clearTimeout(timer)
          reject(Error('模型读取失败'))
          channel?.close()
        }
        this.client.exec(commandFor('model'), (err, stream) => {
          if (err || this.closed || finished) { stream?.close(); return fail() }
          channel = stream
          stream.stderr.resume()
          stream.on('error', fail)
          stream.on('data', b => {
            if (finished) return
            if ((size += b.length) > 49*MAX) return fail()
            parts.push(b)
          })
          stream.on('close', code => {
            if (finished) return
            finished = true
            clearTimeout(timer)
            if (code !== 0 || this.closed) return reject(Error('机器人未提供 2026 款模型'))
            resolve(Buffer.concat(parts))
          })
        })
      })
      return parseModel(bytes)
    } finally { this.modelBusy = false }
  }
  snapshot(config,id) {
    if (typeof id!=='string' || !/^[a-f0-9-]{36}$/.test(id)) return {error:'无效的快照请求'}
    if (this.closed || !this.readOnly || !this.stream) return {error:'请先进入只读状态'}
    if (!config) return {error:'请在 robot.json 同目录配置四路 camera_calibration.json 并重启'}
    this.stopCameraGrid()
    this.stopCamera()
    this.releaseSnapshot()
    this.measurement = new Measurement(id)
    return this.measurement.capture(this.client,commandFor('measure'),config)
  }
  measure(id,camera,u,v) {
    if (this.closed || !this.readOnly || !this.measurement || this.measurement.id!==id)
      return {error:'测量快照已失效，请重新采集'}
    return this.measurement.click(camera,u,v)
  }
  releaseSnapshot(id) {
    if (this.measurement && (id===undefined || this.measurement.id===id)) {
      this.measurement.close()
      this.measurement = null
    }
  }
  // Both preview modes use the existing GStreamer/FFmpeg camera reader.
  // One channel per view prevents delayed frames from crossing camera IDs.
  #preview(id, grid) {
    const feed = {id, at:performance.now(), image:null, closed:false}
    feed.stop = () => {
      if (feed.closed) return
      feed.closed = true
      feed.image = null
      feed.retryAt = performance.now()+4000
      if (feed.stream?.writable) feed.stream.end()
    }
    this.client.exec(commandFor('camera'), (err, stream) => {
      if (err || this.closed || feed.closed) {
        stream?.end()
        return feed.stop()
      }
      feed.stream = stream
      stream.stderr.resume()
      let buf = ''
      stream.setEncoding('ascii')
      stream.on('data', chunk => {
        if (feed.closed) return
        buf += chunk
        if (buf.length > 4*MAX) return feed.stop()
        let end
        while ((end = buf.indexOf('\n')) !== -1) {
          const jpeg = buf.slice(0, end)
          buf = buf.slice(end+1)
          if (jpeg.startsWith('/9j/') && /^[a-zA-Z0-9+/=]+$/.test(jpeg)) {
            feed.at = performance.now()
            feed.image = 'data:image/jpeg;base64,' + jpeg
          }
        }
      })
      stream.on('error',feed.stop).on('close',feed.stop)
      stream.write(JSON.stringify(grid ? {id,grid:true} : {id})+'\n')
    })
    return feed
  }
  stopCamera() {
    clearTimeout(this.previewTimer)
    this.feed?.stop()
    this.feed = null
  }
  camera(id) {
    if (!cameras.includes(id) || this.closed || !this.stream) {
      this.stopCamera()
      return null
    }
    this.stopCameraGrid()
    if (this.feed?.id !== id || this.feed.closed) {
      this.stopCamera()
      this.feed = this.#preview(id,false)
    }
    clearTimeout(this.previewTimer)
    this.previewTimer = setTimeout(() => this.stopCamera(), 2600)
    return performance.now() - this.feed.at < 1000 ? this.feed.image : null
  }
  stopCameraGrid() {
    if (!this.grid) return
    clearTimeout(this.gridTimer)
    for (const feed of this.grid.values()) feed.stop()
    this.grid = null
  }
  cameraGrid(active) {
    // No measurement ID, calibration, or pose is associated with these
    // independent preview images. Never use them as a synchronized set.
    if (active!==true || this.closed || !this.readOnly || !this.stream ||
        (this.measurement && !this.measurement.closed)) {
      this.stopCameraGrid()
      return {}
    }
    this.stopCamera()
    this.grid ??= new Map()
    clearTimeout(this.gridTimer)
    this.gridTimer = setTimeout(()=>this.stopCameraGrid(),2600)
    const images = {}, now = performance.now()
    for (const id of cameras) {
      let feed = this.grid.get(id)
      if (feed && !feed.closed && now-feed.at > 12000) feed.stop()
      if (!feed || (feed.closed && now>=feed.retryAt)) {
        feed = this.#preview(id,true)
        this.grid.set(id,feed)
      }
      if (feed.image && now-feed.at < 1000) images[id] = feed.image
    }
    return images
  }
}
module.exports = { RobotSession, validateCommand, parseModel, commandFor, fingerprint }
