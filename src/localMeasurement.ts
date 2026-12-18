import type {Snapshot} from './protocol'
import type {PointQuery,PointMatch} from './triangulate'

type Reply={ready?:boolean,error?:string} & Partial<PointMatch>

// One worker per capture. Only one request per worker may be in flight.
// A late result cannot enter a replacement worker or revive a cleared point.
export class LocalMeasurement {
  private worker=new Worker(new URL('./vision.worker.ts',import.meta.url),{type:'module'})
  private finish?: (reply:Reply)=>void
  private stopped=false

  constructor(){
    this.worker.onmessage=({data}:MessageEvent<Reply>)=>this.finish?.(data)
    this.worker.onerror=()=>this.dispose()
    this.worker.onmessageerror=()=>this.dispose()
  }
  private request(message:{frame:Snapshot}|PointQuery){
    return new Promise<Reply>((resolve,reject)=>{
      if(this.stopped||this.finish)return reject(Error('本地测量不可用，请重试'))
      this.finish=reply=>{
        this.finish=undefined
        if(reply.error)reject(Error(reply.error))
        else resolve(reply)
      }
      this.worker.postMessage(message)
    })
  }
  async load(frame:Snapshot){
    const reply=await this.request({frame})
    if(!reply.ready)throw Error('相机图像解码失败')
  }
  async point(query:PointQuery):Promise<PointMatch>{
    const {target,marks}=await this.request(query)
    if(!target||target.length!==3||!target.every(Number.isFinite)||
        !marks||marks.length<2||marks.length>4||new Set(marks.map(m=>m.camera)).size!==marks.length||
        marks.some(m=>!Number.isFinite(m.u)||!Number.isFinite(m.v)))throw Error('未找到可靠的共视特征')
    return {target,marks}
  }
  dispose(){
    this.stopped=true
    this.worker.terminate()
    this.finish?.({error:'本地测量已停止'})
  }
}
