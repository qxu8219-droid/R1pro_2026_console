import type {Snapshot,XYZ} from './protocol'
import type {Pixel} from './triangulate'

type Reply={ready?:boolean,target?:XYZ,error?:string}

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
  private request(message:{frame:Snapshot}|{clicks:Pixel[]}){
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
  async point(clicks:Pixel[]){
    const {target}=await this.request({clicks})
    if(!target||target.length!==3||!target.every(Number.isFinite))throw Error('无法定位选点')
    return target
  }
  dispose(){
    this.stopped=true
    this.worker.terminate()
    this.finish?.({error:'本地测量已停止'})
  }
}
