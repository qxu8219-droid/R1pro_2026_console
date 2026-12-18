const cameras = ['head_left','head_right','wrist_left','wrist_right']
const expired = '测量快照已失效，请重新采集'
function vector(a, n) {
  return Array.isArray(a) && a.length===n && a.every(v=>Number.isFinite(v) && Math.abs(v)<10)
}

// One SSH channel owns one synchronized set. Never reuse a channel after a lost reply or
// allow a delayed click from an earlier snapshot to select a different image.
class Measurement {
  constructor(id) {
    this.id = id
    this.chunks = []
    this.size = 0
  }
  capture(client, command, config) {
    this.sizes = Object.fromEntries(cameras.map(name=>[name, config.intrinsics[name].image_size]))
    const result = this.wait(20000)
    client.exec(command, (err, stream)=>{
      if (err || this.closed) {
        stream?.close()
        return this.close('无法启动只读测量')
      }
      this.stream = stream
      stream.stderr.resume()
      stream.setEncoding('utf8')
      stream.on('error',()=>this.close())
      stream.on('close',()=>this.close('测量进程退出，请检查机器人端 NumPy、OpenCV 和 PyAV'))
      stream.on('data',chunk=>this.receive(chunk))
      stream.write(JSON.stringify(config)+'\n')
    })
    return result
  }
  click(camera,u,v) {
    if (!this.ready || this.closed) return {error:expired}
    if (this.resolve) return {error:'正在匹配，请稍候'}
    if (!Number.isFinite(u) || !Number.isFinite(v) || u<0 || v<0 ||
        !cameras.includes(camera) || u>=this.sizes[camera][0] || v>=this.sizes[camera][1])
      return {error:'请在画面内选点'}
    const result = this.wait(5000)
    this.stream.write(JSON.stringify([camera,u,v])+'\n')
    return result
  }
  wait(ms) {
    this.timeout = setTimeout(()=>this.close('测量超时，请重新采集'),ms)
    return new Promise(resolve=>{this.resolve=resolve})
  }
  close(error=expired) {
    if (this.closed) return
    this.closed = true
    this.chunks.length = 0
    clearTimeout(this.timeout)
    clearTimeout(this.expiry)
    this.resolve?.({error})
    this.resolve = null
    this.stream?.end()
    this.stream?.close()
    this.stream = null
  }
  receive(chunk) {
    if (this.closed) return
    // Calling endsWith on the accumulated multi-MiB line repeatedly flattens
    // the string, blocking status processing. Join once at the delimiter.
    const limit = this.ready ? 2048 : 17*1024*1024
    if (!this.resolve) return this.close()
    if ((this.size+=chunk.length)>limit) return this.close('测量数据过大，请检查相机分辨率')
    this.chunks.push(chunk)
    if (!chunk.endsWith('\n')) return
    try {
      const {error,jpeg,joints,left,right,target} = JSON.parse(this.chunks.join(''))
      this.chunks.length = 0
      this.size = 0
      clearTimeout(this.timeout)
      if (typeof error==='string' && error && error.length<=120) {
        if (!this.ready) return this.close(error)
        this.resolve({error})
      } else if (!this.ready) {
        if (!vector(left,3) || !vector(right,3) || !vector(joints.left,7) || !vector(joints.right,7) ||
            !vector(joints.torso,4)) return this.close()
        const images = {}
        for (const name of cameras) {
          const encoded = jpeg[name]
          if (typeof encoded!=='string' || encoded.length>4*1024*1024 || !encoded.startsWith('/9j/') ||
              !/^[A-Za-z0-9+/]+={0,2}$/.test(encoded)) return this.close('测量画面不完整，请重新采集')
          images[name] = 'data:image/jpeg;base64,'+encoded
        }
        this.ready = true
        this.expiry = setTimeout(()=>this.close(),120000)
        this.resolve({id:this.id,images,sizes:this.sizes,left,right,joints})
      } else if (vector(target,3)) {
        this.resolve({target})
      } else return this.close()
      this.resolve = null
    } catch { this.close('测量数据格式异常') }
  }
}
module.exports = {Measurement, cameras}
