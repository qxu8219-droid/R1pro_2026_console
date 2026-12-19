import {Projection, type Lens} from './pointMatcher'
import {disparityMap} from './denseStereo'
import {computeHeadDepth} from './depthGeometry'
import {decodePixels} from './visionPixels'
import type {DepthMap} from './depthSample'
import {demoDepth} from './measurementDemo'

type Heads<T>=Record<'head_left'|'head_right',T>
export type DepthRequest = {demo:true} | {demo:false,lenses:Heads<Lens>,images:Heads<string>}

async function compute(request:DepthRequest):Promise<DepthMap>{
  if(request.demo)return demoDepth()
  const {images,lenses}=request
  const left=await decodePixels(images.head_left,lenses.head_left.image_size,true)
  const right=await decodePixels(images.head_right,lenses.head_right.image_size,true)
  const gray={head_left:left.gray,head_right:right.gray}
  const rgb={head_left:left.rgb!,head_right:right.rgb!}
  return computeHeadDepth(Projection,lenses,gray,disparityMap,480,rgb)
}

self.onmessage=async({data}:MessageEvent<DepthRequest>)=>{
  try {
    const map=await compute(data)
    const transfer:Transferable[]=[map.z.buffer,map.xyz.buffer]
    if(map.estimatedZ&&map.estimatedSupport)transfer.push(map.estimatedZ.buffer,map.estimatedSupport.buffer)
    self.postMessage({map},{transfer})
  }catch{
    self.postMessage({error:'无法计算深度图，请检查头部双目标定和图像尺寸'})
  }
}
