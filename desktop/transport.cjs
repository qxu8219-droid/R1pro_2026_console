const { Client } = require('ssh2')
const { createHash } = require('node:crypto')
const { readFileSync } = require('node:fs')
const { deflateSync } = require('node:zlib')
const path = require('node:path')
const { validLogin, validPin } = require('./config.cjs')

const MAX = 1024 * 1024
const cameras = ['head_left', 'head_right', 'wrist_left', 'wrist_right']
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
  if (!['guard', 'model', 'camera'].includes(name)) throw Error('无效程序')
  const files = name === 'guard' ? ['ros','sdk_model','kinematics','step','guard']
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
  constructor(send, done, trustedPin, {confirm, onLogin} = {}) {
    this.trustedPin = trustedPin
    this.confirm = confirm
    this.onLogin = onLogin
    this.send = send
    this.done = done
    this.client = new Client()
    this.closed = false
    this.stamp = -1
    this.enabled = false
  }
  start({host, username, password, remember = true}) {
    // Only an explicitly missing profile can enter the native confirmation flow.
    const first = this.trustedPin === null && typeof this.confirm === 'function' && typeof this.onLogin === 'function'
    if (!first && !validPin(this.trustedPin)) return this.close('设备配置无效，请修复后重启应用')
    if (!validLogin(host, username) || typeof remember !== 'boolean' ||
        typeof password !== 'string' || !password.length || password.length > 1024)
      return this.close('请检查 IPv4 地址、用户名和密码')
    let failure, verifiedPin
    // ssh2 waits for verify() before it starts authentication. Never return
    // a Promise from hostVerifier: ssh2 would treat it as a truthy decision.
    const hostVerifier = (key, verify) => {
      if (this.closed) return false
      const pin = fingerprint(key)
      const expected = verifiedPin || this.trustedPin
      if (expected) {
        if (pin !== expected) {
          failure = 'SSH 主机指纹不匹配，已拒绝连接。请联系管理员重新核实设备身份，原绑定未更改'
          return false
        }
        verifiedPin = pin
        return true
      }
      this.prompt = new AbortController()
      this.watch(120000)
      this.confirm(host, pin, this.prompt.signal).then(accepted => {
        if (this.closed) return
        this.prompt = null
        if (accepted !== true) {
          failure = '已取消核验，未绑定机器人'
          return verify(false)
        }
        verifiedPin = pin
        this.watch(16000)
        verify(true)
      }).catch(() => this.close('无法核验机器人身份，已取消连接'))
    }
    const authHandler = () => {
      if (this.closed || failure || !verifiedPin || !password) return false
      const auth = {type:'password', username, password}
      password = undefined
      return auth
    }
    this.client.once('ready', () => {
      if (this.closed) return
      if (!verifiedPin) return this.close('未核验机器人身份，已拒绝连接')
      try {
        this.onLogin?.({host, username, pin:verifiedPin, remember})
      } catch {
        return this.close('无法保存设备绑定或登录偏好，已断开。请检查用户配置和写入权限后重启应用')
      }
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
              } else if (msg.type !== 'event') continue
              this.send(msg)
            } catch { return this.close('反馈格式异常，请检查机器人服务') }
          }
        })
        stream.on('error', () => this.close('控制通道中断'))
        stream.on('close', () => this.close('远端进程退出，请检查 ROS 2 和星海图 SDK'))
      })
    }).on('error', err => {
      if (failure) return this.close(failure)
      if (err.level === 'handshake' && err.message.includes('no matching host key format'))
        return this.close('设备未提供 Ed25519 主机密钥，已拒绝连接。请联系管理员核实设备身份')
      this.close(err.level === 'client-authentication' ?
        'SSH 认证失败，请检查用户名和密码' : 'SSH 连接失败，请检查网络和机器人地址')
    }).on('close', () => this.close('SSH 已断开'))
    this.watch(16000)
    try {
      this.client.connect({host, port:22, username, hostVerifier, authHandler,
        algorithms:{serverHostKey:['ssh-ed25519']}, readyTimeout:first ? 0 : 12000,
        keepaliveInterval:3000, keepaliveCountMax:2})
    } catch { this.close('无法建立 SSH 连接') }
  }
  watch(ms) {
    clearTimeout(this.timer)
    this.timer = setTimeout(() => this.close('连接机器人超时，已关闭会话'), ms)
  }
  write(cmd) {
    // Commands are forwarded as issued. Feedback does not gate them.
    return !this.closed && !!this.stream?.writable && validateCommand(cmd) && this.#transmit(cmd)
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
    this.stopCamera()
    this.closed = true
    clearTimeout(this.timer)
    this.prompt?.abort()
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
  stopCamera() {
    const old = this.feed
    this.feed = null
    if (old?.stream?.writable) old.stream.end()
    if (old) clearTimeout(old.timeout)
  }
  // One read-only ROS subscriber per selected camera. A new channel on switch
  // keeps delayed frames from being labelled as a different camera.
  camera(id) {
    if (!cameras.includes(id) || this.closed || !this.stream) {
      this.stopCamera()
      return null
    }
    if (this.feed?.id !== id) {
      this.stopCamera()
      const feed = this.feed = {id, at:0, image:null}
      this.client.exec(commandFor('camera'), (err, stream) => {
        if (err || this.closed || this.feed !== feed) {
          stream?.end()
          if (feed === this.feed) this.stopCamera()
          return
        }
        feed.stream = stream
        stream.stderr.resume()
        let buf = ''
        stream.setEncoding('ascii')
        stream.on('data', chunk => {
          if (feed !== this.feed) return
          buf += chunk
          if (buf.length > 4*MAX) return this.stopCamera()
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
        const clear = () => { if (feed === this.feed) this.stopCamera() }
        stream.on('error', clear).on('close', clear)
        stream.write(JSON.stringify({id})+'\n')
      })
    }
    clearTimeout(this.feed.timeout)
    this.feed.timeout = setTimeout(() => this.stopCamera(), 2600)
    return performance.now() - this.feed.at < 1000 ? this.feed.image : null
  }
}
module.exports = { RobotSession, validateCommand, parseModel, commandFor, fingerprint }
