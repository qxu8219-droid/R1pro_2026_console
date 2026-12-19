import {Projection, type Lens} from './pointMatcher'
import {disparityMap} from './denseStereo'
import {computeHeadDepth} from './depthGeometry'
import {grayscale} from './visionPixels'
import {demoDepth} from './measurementDemo'

type Heads<T>=Record<'head_left'|'head_right',T>
export type DepthRequest = {demo:true} | {demo:false,lenses:Heads<Lens>,images:Heads<string>}

async function compute(request:DepthRequest){
  if(request.demo)return demoDepth()
  const {images,lenses}=request
  const gray={
    head_left:await grayscale(images.head_left,lenses.head_left.image_size),
    head_right:await grayscale(images.head_right,lenses.head_right.image_size)
  }
  return computeHeadDepth(Projection,lenses,gray,disparityMap,480)
}

self.onmessage=async({data}:MessageEvent<DepthRequest>)=>{
  try {
    const map=await compute(data)
    self.postMessage({map},{transfer:[map.z.buffer,map.xyz.buffer]})
  }catch{
    self.postMessage({error:'无法计算深度图，请检查头部双目标定和图像尺寸'})
  }
}
