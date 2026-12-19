import type {Lens,Projection} from './pointMatcher'
import type {XYZ} from './protocol'
import type {DepthMap} from './depthSample'
import type {disparityMap} from './denseStereo'
import {estimateSurfaces} from './depthSurface.ts'

type HeadPair<T>=Record<'head_left'|'head_right',T>
const near=.18,far=3
const dot=(a:XYZ,b:XYZ)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
const cross=(a:XYZ,b:XYZ):XYZ=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
function unit(a:XYZ):XYZ {
  const d=Math.hypot(...a)
  if(!(d>1e-8))throw Error('双目光轴或基线无效')
  return [a[0]/d,a[1]/d,a[2]/d]
}

function bilinear(p:Uint8Array,width:number,x:number,y:number,stride=1,channel=0){
  const u=Math.floor(x),v=Math.floor(y),i=(v*width+u)*stride+channel,j=i+width*stride
  const a=x-u,b=y-v
  return (1-b)*((1-a)*p[i]+a*p[i+stride])+b*((1-a)*p[j]+a*p[j+stride])
}

/** Rectify the two head cameras, match horizontally, then return optical Z
 * and base_link XYZ at LEFT ORIGINAL image pixel centres. Z=0 is unknown. */
export function computeHeadDepth(Camera:typeof Projection,lenses:HeadPair<Lens>,gray:HeadPair<Uint8Array>,
    match:typeof disparityMap,maxWidth=480,rgb?:HeadPair<Uint8Array>):DepthMap {
  const left=new Camera('head_left',lenses.head_left)
  const right=new Camera('head_right',lenses.head_right)
  const origin=left.origin
  const baseline:XYZ=[right.origin[0]-origin[0],right.origin[1]-origin[1],right.origin[2]-origin[2]]
  const B=Math.hypot(...baseline)
  const ex=unit(baseline)
  if(B<.08||B>.16||dot(ex,left.right)<.95||dot(left.axis,right.axis)<.95)
    throw Error('头部双目外参不一致')
  // Shared horizontal axis points from the left optical centre to the right.
  // The mean optical axis is orthogonalised to the baseline.
  const ey=unit(cross([left.axis[0]+right.axis[0],left.axis[1]+right.axis[1],left.axis[2]+right.axis[2]],ex))
  const ez=cross(ex,ey)

  if(!Number.isInteger(maxWidth)||maxWidth<64||maxWidth>1024)throw Error('深度图尺寸无效')
  const scale=Math.min(1,maxWidth/Math.max(left.w,left.h))
  const width=Math.round(scale*left.w),height=Math.round(scale*left.h),n=width*height
  const cx=(left.k[0][2]+.5)*width/left.w-.5,cy=(left.k[1][2]+.5)*height/left.h-.5
  const nominal=Math.min(left.k[0][0]*width/left.w,left.k[1][1]*height/left.h)
  let f=nominal
  const rx=new Float32Array(n),ry=new Float32Array(n),axial=new Float32Array(n)
  let minFactor=Infinity,maxFactor=0
  for(let y=0,i=0;y<height;y++)for(let x=0;x<width;x++,i++){
    let ray:XYZ
    try{ray=left.bearing((x+.5)*left.w/width-.5,(y+.5)*left.h/height-.5)}
    catch{continue} // Includes the unsupported part of a rational lens.
    const z=dot(ray,ez)
    if(z<=.1)continue
    const u=dot(ray,ex)/z,v=dot(ray,ey)/z
    rx[i]=u
    ry[i]=v
    axial[i]=dot(ray,left.axis)/z
    minFactor=Math.min(minFactor,axial[i])
    maxFactor=Math.max(maxFactor,axial[i])
    // Fit the valid field of view into the rectified grid. Do not let a
    // single extreme peripheral ray collapse the whole image.
    if(u!==0)f=Math.min(f,(u>0?width-.5-cx:-.5-cx)/u)
    if(v!==0)f=Math.min(f,(v>0?height-.5-cy:-.5-cy)/v)
  }
  f=Math.max(f,.55*nominal)
  if(!Number.isFinite(minFactor)||maxFactor<=0)throw Error('无有效左目光线')

  function rectify(eye:Projection,image:Uint8Array,source?:Uint8Array){
    if(!(image instanceof Uint8Array)||image.length!==eye.w*eye.h)throw Error('双目尺寸与标定不一致')
    if(rgb&&(!(source instanceof Uint8Array)||source.length!==image.length*3))throw Error('双目彩色图像尺寸无效')
    const pixels=new Uint8Array(n),valid=new Uint8Array(n),colour=source?new Uint8Array(n*3):undefined
    const dx=eye.local(ex),dy=eye.local(ey),dir=eye.local(ez),uv:[number,number]=[0,0]
    // Separable triangular weights over the source footprint. At 4×
    // reduction this is a 5×5 set of bilinear samples two pixels apart.
    const ratio=eye.w/width,step=ratio/2
    const radius=ratio>=3?2:ratio>1?1:0
    const margin=radius*step,weight=(radius+1)**4
    for(let y=0,i=0;y<height;y++)for(let x=0;x<width;x++,i++){
      const u=(x-cx)/f,v=(y-cy)/f
      if(!eye.project(dir[0]+u*dx[0]+v*dy[0],dir[1]+u*dx[1]+v*dy[1],dir[2]+u*dx[2]+v*dy[2],uv))continue
      const [sx,sy]=uv
      if(sx<margin||sy<margin||sx>=eye.w-1-margin||sy>=eye.h-1-margin)continue
      let sum=0,red=0,green=0,blue=0
      for(let j=-radius;j<=radius;j++)for(let k=-radius;k<=radius;k++){
        const tap=(radius+1-Math.abs(j))*(radius+1-Math.abs(k))
        const tx=sx+k*step,ty=sy+j*step
        sum+=tap*bilinear(image,eye.w,tx,ty)
        if(source){
          red+=tap*bilinear(source,eye.w,tx,ty,3,0)
          green+=tap*bilinear(source,eye.w,tx,ty,3,1)
          blue+=tap*bilinear(source,eye.w,tx,ty,3,2)
        }
      }
      valid[i]=1
      pixels[i]=Math.round(sum/weight)
      if(colour){
        colour[i*3]=Math.round(red/weight)
        colour[i*3+1]=Math.round(green/weight)
        colour[i*3+2]=Math.round(blue/weight)
      }
    }
    return {pixels,valid,colour}
  }
  const l=rectify(left,gray.head_left,rgb?.head_left),r=rectify(right,gray.head_right,rgb?.head_right)
  // A common principal point gives d=f*B/Zrect. Include the small change
  // of optical axis between rectified Z and physical left-camera Z.
  const minD=Math.max(1,Math.floor(f*B*minFactor/far)-1)
  const maxD=Math.min(width-1,Math.ceil(f*B*maxFactor/near)+1)
  const disparity=match(l.pixels,r.pixels,l.valid,r.valid,width,height,minD,maxD,l.colour,r.colour)
  if(!(disparity instanceof Float32Array)||disparity.length!==n)throw Error('视差图尺寸无效')
  const surfaces=l.colour&&r.colour?
    estimateSurfaces(disparity,l.colour,r.colour,l.valid,r.valid,width,height,minD,maxD):undefined
  const estimatedZ=surfaces?new Float32Array(n):undefined
  const estimatedSupport=surfaces?new Uint8Array(n):undefined
  const z=new Float32Array(n),xyz=new Float32Array(3*n)
  for(let i=0;i<n;i++){
    if(!axial[i])continue
    const x=Math.round(cx+f*rx[i]),y=Math.round(cy+f*ry[i])
    if(x<0||x>=width||y<0||y>=height)continue
    const k=y*width+x,d=disparity[k]||surfaces?.inferred[k]||0
    if(!l.valid[k]||!(d>=minD&&d<=maxD)||x<d||!r.valid[k-Math.round(d)])continue
    const distance=f*B/d
    const depth=distance*axial[i]
    if(depth<near||depth>far)continue
    if(disparity[k])z[i]=depth
    else if(surfaces&&estimatedZ&&estimatedSupport){
      estimatedZ[i]=depth
      estimatedSupport[i]=surfaces.support[k]
    }
    for(let j=0;j<3;j++)xyz[i*3+j]=origin[j]+distance*(ez[j]+rx[i]*ex[j]+ry[i]*ey[j])
  }
  return {width,height,z,xyz,origin,estimatedZ,estimatedSupport}
}
