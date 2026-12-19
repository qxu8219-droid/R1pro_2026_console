// Decode once, locally. The JPEG displayed in the tile is also the source
// of the matching pixels. Never subscribe to the camera or read live state.
export async function grayscale(url:string,[w,h]:[number,number]){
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
