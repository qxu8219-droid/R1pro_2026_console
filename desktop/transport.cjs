const { Client } = require('ssh2')
const { createHash } = require('node:crypto')
const { readFileSync } = require('node:fs')
const { deflateSync } = require('node:zlib')
const path = require('node:path')
const { validLogin, validPin } = require('./config.cjs')

const MAX = 1024 * 1024
const INPUT_FRESH_MS = 300
const cameras = ['head_left', 'head_right', 'wrist_left', 'wrist_right']
const directions = ['forward', 'back', 'left', 'right', 'turn_left', 'turn_right', 'stop']
function fingerprint(key) {
  return 'SHA256:' + createHash('sha256').update(key).digest('base64').replace(/=+$/, '')
}
function validateCommand(c) {
  if (!c || typeof c !== 'object') return false
  if (c.op === 'stop' || c.op === 'pause') return true
  if (!Number.isSafeInteger(c.stamp) || c.stamp < 0) return false
  if (c.op === 'arm') return true
  if (c.op === 'pulse') return directions.includes(c.dir) && [0.03, 0.06, 0.1].includes(c.speed)
  if (c.op === 'step') return ['forward','back','left','right'].includes(c.dir) &&
    Number.isInteger(c.mm) && c.mm >= 10 && c.mm <= 300 && [0.03,0.06,0.1].includes(c.speed)
  if (c.arm !== 'left' && c.arm !== 'right') return false
  if (c.op === 'ee') return ['x','y','z'].includes(c.axis) &&
    Number.isInteger(c.mm) && c.mm !== 0 && Math.abs(c.mm) <= 200 &&
    (c.speed_mm_s === undefined || [7.5,15,30].includes(c.speed_mm_s))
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
  constructor(send, done, trustedPin, isForeground = () => true) {
    this.trustedPin = trustedPin
    this.isForeground = isForeground
    this.send = send
    this.done = done
    this.client = new Client()
    this.closed = false
    this.stamp = -1
    this.stopStamp = null
    this.arming = false
    this.pausing = false
    this.neutralStamps = new Map()
    this.resuming = false
    this.motionFloor = -1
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
        if (err) return this.close('无法启动只读监测进程')
        this.stream = stream
        this.watch(12000)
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
                if (msg.stamp <= this.stamp) continue
                this.#observeStatus(msg)
                if (this.closed) return
                this.watch(1500)
              } else if (msg.type !== 'event') continue
              this.send(msg)
            } catch { return this.close('反馈格式异常，请检查机器人服务') }
          }
        })
        stream.on('error', () => this.close('监测通道中断'))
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
    this.timer = setTimeout(() => this.close('连接或状态反馈超时，已关闭会话'), ms)
  }
  #pruneNeutralStamps(now, consumed = -1) {
    // Stamps identify robot frames. Local age also expires a stalled stream.
    for (const [stamp, received] of this.neutralStamps) {
      if (stamp <= consumed || this.stamp - stamp > INPUT_FRESH_MS || now - received > INPUT_FRESH_MS) {
        this.neutralStamps.delete(stamp)
      }
    }
  }
  #observeStatus({stamp, enabled, data:{state}}) {
    if (enabled && !this.enabled) this.motionFloor = stamp
    this.enabled = enabled
    this.stamp = stamp
    if (enabled) this.arming = false
    if (!enabled || state?.control_paused !== true) this.neutralStamps.clear()
    if (!enabled && state?.mode === 'disarmed') {
      this.stopStamp = null
      this.pausing = this.resuming = false
      return
    }
    if (!enabled || this.stopStamp !== null) return
    if (state?.control_paused === true) {
      this.pausing = true
      if (this.isForeground()) {
        // IPC can trail telemetry. Accept a short window of actual frames
        // from this foreground pause, never arbitrary intervening numbers.
        const now = performance.now()
        this.#pruneNeutralStamps(now)
        this.neutralStamps.set(stamp,now)
      } else this.neutralStamps.clear()
      // Acknowledge only this parked status. Never synthesize a control pulse.
      this.#transmit({op:'park_ack',stamp})
    } else if (state?.control_paused === false && this.resuming && this.isForeground()) {
      this.pausing = this.resuming = false
      this.motionFloor = stamp
    }
  }
  write(cmd) {
    if (this.closed || !this.stream?.writable || !validateCommand(cmd)) return false
    if (cmd.op === 'pause' && this.arming) cmd = {op:'stop'}
    if (cmd.op === 'stop') {
      // Electron and the renderer can observe the same focus/keyboard event.
      // Drop queued movement until the guard confirms release.
      if (this.stopStamp === this.stamp) return false
      this.stopStamp = this.stamp
      this.arming = false
      this.neutralStamps.clear()
      return this.#transmit({op:'stop'})
    }
    if (this.stopStamp !== null) return false
    if (cmd.op === 'pause') {
      if (!this.enabled) return false
      this.neutralStamps.clear()
      if (this.pausing && !this.resuming) return false
      this.pausing = true
      this.resuming = false
      return this.#transmit({op:'pause'})
    }
    if (!this.isForeground()) {
      this.neutralStamps.clear()
      return false
    }
    if (cmd.stamp < this.motionFloor) return false
    if (cmd.op !== 'arm' && !this.enabled) return false
    if (this.pausing) {
      if (cmd.op !== 'pulse' || cmd.dir !== 'stop') return false
      const now = performance.now()
      this.#pruneNeutralStamps(now)
      if (!this.neutralStamps.has(cmd.stamp)) return false
      this.#pruneNeutralStamps(now,cmd.stamp)
      this.resuming = true
    }
    if (cmd.stamp > this.stamp || cmd.stamp < this.stamp-INPUT_FRESH_MS) {
      const label = {ee:'末端',jog:'关节',step:'底盘步进',grip:'夹爪'}[cmd.op]
      if (this.enabled && label && cmd.stamp < this.stamp-INPUT_FRESH_MS) {
        this.send({type:'event', level:'warn', code:'plan_rejected', op:cmd.op, stamp:cmd.stamp,
          message:label+'请求未执行，所用反馈已过期，指令未发送'})
      }
      return false
    }
    if (cmd.op === 'arm') {
      if (this.modelBusy || this.enabled || this.arming) return false
      this.arming = true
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
    this.stopCamera()
    this.closed = true
    clearTimeout(this.timer)
    if (this.stream?.writable) this.stream.end(this.stopStamp === this.stamp ? undefined : '{"op":"stop"}\n')
    if (this.enabled || this.arming || this.stopStamp !== null) {
      reason = (reason || 'SSH 已断开') + ' · 停控未确认，请立即现场确认停车'
    }
    this.done(reason)
    // Allow the guard to disarm on EOF before closing the whole transport.
    setTimeout(() => this.client.end(), this.stream ? 850 : 0)
  }
  async model() {
    if (!this.stream || this.closed || this.enabled || this.arming || this.stopStamp !== null || this.modelBusy) throw Error('请在只读状态下加载模型')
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
