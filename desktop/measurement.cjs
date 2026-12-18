const cameras = ['head_left','head_right','wrist_left','wrist_right']
function vector(a,n) {
  return Array.isArray(a) && a.length===n && a.every(v=>Number.isFinite(v) && Math.abs(v)<10)
}

function unpack(id, intrinsics, data) {
  const {jpeg,joints,left,right,capturedAt,skewMs} = data
  if (!Number.isSafeInteger(capturedAt) || capturedAt<=0 || capturedAt>8640000000000000 ||
      !Number.isFinite(skewMs) || skewMs<0 || skewMs>10 || !vector(left,3) || !vector(right,3) ||
      !vector(joints.left,7) || !vector(joints.right,7) || !vector(joints.torso,4) ||
      ![joints.gripLeft,joints.gripRight].every(v=>v===null||Number.isFinite(v))) {
    throw Error('快照缺少有效的拍摄时间或关节姿态')
  }
  const images={}, sizes={}, lenses={}
  for (const name of cameras) {
    const encoded=jpeg[name], pose=data.cameras[name]
    if (typeof encoded!=='string' || encoded.length>4*1024*1024 || !encoded.startsWith('/9j/') ||
        !/^[A-Za-z0-9+/]+={0,2}$/.test(encoded)) throw Error('四路图像不完整')
    if (!Array.isArray(pose) || pose.length!==4 || !pose.every(row=>vector(row,4)))
      throw Error('缺少拍摄时的相机位姿')
    images[name]='data:image/jpeg;base64,'+encoded
    sizes[name]=intrinsics[name].image_size
    lenses[name]={...intrinsics[name],T_base_camera:pose}
  }
  return {id,images,sizes,lenses,capturedAt,skewMs,left,right,joints}
}

// Only the acquisition owns an SSH channel. A complete reply belongs to the
// local viewer and needs no remote process, heartbeat or click requests.
class Measurement {
  constructor(id) {
    this.id = id
    this.chunks = []
    this.size = 0
  }
  capture(client, command, config) {
    this.intrinsics = config.intrinsics
    this.timeout = setTimeout(()=>this.close('采集超时，请重新采集'),20000)
    const result = new Promise(resolve=>{this.resolve=resolve})
    client.exec(command, (err, stream)=>{
      if (err || this.closed) {
        stream?.close()
        return this.close('无法启动只读测量')
      }
      this.stream = stream
      stream.stderr.resume()
      stream.setEncoding('utf8')
      stream.on('error',()=>this.close('快照传输中断'))
      stream.on('close',()=>this.close('采集进程退出，请检查机器人端 NumPy、OpenCV 和 PyAV'))
      stream.on('data',chunk=>this.receive(chunk))
      stream.write(JSON.stringify(config)+'\n')
    })
    return result
  }
  close(error='已取消采集') {
    if (this.closed) return
    this.closed = true
    this.chunks.length = 0
    clearTimeout(this.timeout)
    this.resolve?.({error})
    this.resolve = null
    this.stream?.end()
    this.stream?.close()
    this.stream = null
  }
  receive(chunk) {
    if (this.closed) return
    // Join once at the delimiter to avoid blocking the status channel.
    if ((this.size+=chunk.length)>17*1024*1024) return this.close('测量数据过大，请检查相机分辨率')
    this.chunks.push(chunk)
    if (!chunk.endsWith('\n')) return
    try {
      const data=JSON.parse(this.chunks.join(''))
      if (typeof data.error==='string' && data.error && data.error.length<=120) return this.close(data.error)
      this.resolve(unpack(this.id,this.intrinsics,data))
      this.resolve=null
      this.close()
    } catch { this.close('测量数据不完整或格式异常，请重新采集') }
  }
}
module.exports = {Measurement, cameras}
