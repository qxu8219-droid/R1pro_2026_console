import {PointMatcher} from './pointMatcher'
import {refineHeadPair} from './guidedMatch'
import {locate, type PointQuery, type Pixel} from './triangulate'
import type {CameraId,Snapshot} from './protocol'

type Request={frame:Snapshot}|PointQuery
let matcher:PointMatcher|undefined
let refine:((clicks:Pixel[])=>Pixel[])|undefined

// Decode once, locally. The JPEG displayed in the tile is also the source
// of the matching pixels. Never subscribe to the camera or read live state.
async function grayscale(url:string,[w,h]:[number,number]){
  const raw=atob(url.slice(url.indexOf(',')+1))
  const bytes=new Uint8Array(raw.length)
  for(let i=0;i<raw.length;i++)bytes[i]=raw.charCodeAt(i)
  const bitmap=await createImageBitmap(new Blob([bytes],{type:'image/jpeg'}))
  try{
    if(bitmap.width!==w||bitmap.height!==h)throw Error('快照尺寸与标定不符')
    const ctx=new OffscreenCanvas(w,h).getContext('2d',{willReadFrequently:true})
    if(!ctx)throw Error('无法解码相机画面')
    ctx.drawImage(bitmap,0,0)
    const rgba=ctx.getImageData(0,0,w,h).data
    const pixels=new Uint8Array(w*h)
    for(let i=0,j=0;i<pixels.length;i++,j+=4){
      pixels[i]=(77*rgba[j]+150*rgba[j+1]+29*rgba[j+2]+128)>>8
    }
    return pixels
  }finally{bitmap.close()}
}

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
