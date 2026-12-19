import {grayscale} from './visionPixels'
import {PointMatcher} from './pointMatcher'
import {refineHeadPair} from './guidedMatch'
import {locate, type PointQuery, type Pixel} from './triangulate'
import type {CameraId,Snapshot} from './protocol'

type Request={frame:Snapshot}|PointQuery
let matcher:PointMatcher|undefined
let refine:((clicks:Pixel[])=>Pixel[])|undefined

self.onmessage=async({data}:MessageEvent<Request>)=>{
  try{
    if('frame' in data){
      const {images,lenses,sizes}=data.frame
      if(!lenses)throw Error('缺少拍摄时的相机位姿')
      const gray={} as Record<CameraId,Uint8Array>
      for(const key of Object.keys(images) as CameraId[]){
        gray[key]=await grayscale(images[key],sizes[key])
      }
      const geometry=new PointMatcher(lenses,gray)
      matcher=geometry
      refine=clicks=>refineHeadPair(geometry,gray,sizes,clicks)
      self.postMessage({ready:true})
      return
    }
    if(!matcher)throw Error('图像尚未准备好')
    self.postMessage(locate(matcher,data,refine))
  }catch(error){
    self.postMessage({error:error instanceof Error?error.message:'无法计算测量结果'})
  }
}
