import type {XYZ} from './protocol'

/** Measured and inferred optical Z are disjoint. XYZ is in base_link, in metres. */
export type DepthMap={width:number,height:number,z:Float32Array,xyz:Float32Array,origin:XYZ,
  estimatedZ?:Float32Array,estimatedSupport?:Uint8Array}
export class MissingCentre extends Error {}
export type GridPoint={x:number,y:number}
export type DepthSample=GridPoint & {target:XYZ,depth:number,range:number,support:number,estimated?:true}

function contains(map:DepthMap,{x,y}:GridPoint){
  const {width:w,height:h}=map
  return Number.isInteger(w)&&Number.isInteger(h)&&Number.isInteger(x)&&Number.isInteger(y)&&
    x>=0&&x<w&&y>=0&&y<h&&map.z.length===w*h&&map.xyz.length===3*w*h&&
    map.origin.length===3&&map.origin.every(Number.isFinite)
}

function valid(map:DepthMap,i:number){
  const {z,xyz}=map
  return z[i]>0&&Number.isFinite(z[i])&&Number.isFinite(xyz[i*3])&&
    Number.isFinite(xyz[i*3+1])&&Number.isFinite(xyz[i*3+2])
}

// No line through a hole may leave every supporting measurement on one
// side. Testing only the horizontal/vertical extents misses diagonal edges.
function surrounds(indices:number[],w:number,cx:number,cy:number){
  const bearings=indices.map(i=>Math.atan2(Math.floor(i/w)-cy,i%w-cx)).sort((a,b)=>a-b)
  let previous=bearings[bearings.length-1]-2*Math.PI
  for(const angle of bearings){
    if(angle-previous>=Math.PI-1e-9)return false
    previous=angle
  }
  return true
}

/** Only the hover probe may request a labelled surface estimate. */
export function depthAt(map:DepthMap,p:GridPoint,showEstimates=false):DepthSample|null {
  if(!contains(map,p))return null
  const {origin,xyz}=map,i=p.y*map.width+p.x
  const direct=valid(map,i)
  const depth=direct?map.z[i]:map.estimatedZ?.[i]
  const support=direct?1:map.estimatedSupport?.[i]
  if(!direct&&(!showEstimates||map.z[i]!==0||!support||support<4))return null
  if(!depth||depth<=0||!Number.isFinite(depth)||!support)return null
  const target:XYZ=[xyz[i*3],xyz[i*3+1],xyz[i*3+2]]
  const range=Math.hypot(target[0]-origin[0],target[1]-origin[1],target[2]-origin[2])
  if(!(range>0&&Number.isFinite(range)))return null
  const result={x:p.x,y:p.y,target,depth,range,support}
  return direct?result:{...result,estimated:true}
}

/** Use only the depth-connected patch at the click or box centre.
 * A box does not imply that its largest (often background) plane is the object.
 */
export function sampleDepth(map:DepthMap,from:GridPoint,to?:GridPoint):DepthSample {
  if(!contains(map,from)||(to&&!contains(map,to)))throw Error('请选择深度图范围内的位置')
  const {width:w,height:h,z}=map
  const x0=to?Math.min(from.x,to.x):Math.max(0,from.x-2)
  const x1=to?Math.max(from.x,to.x):Math.min(w-1,from.x+2)
  const y0=to?Math.min(from.y,to.y):Math.max(0,from.y-2)
  const y1=to?Math.max(from.y,to.y):Math.min(h-1,from.y+2)
  const cx=to?(x0+x1)/2:from.x,cy=to?(y0+y1)/2:from.y
  const distance2=(x:number,y:number)=>(x-cx)**2+(y-cy)**2

  // Limit hole recovery to two depth cells. Retain the exact click when valid.
  const near:number[]=[]
  let seed=-1,nearest=Infinity
  for(let y=Math.max(y0,Math.ceil(cy-2));y<=Math.min(y1,cy+2);y++){
    for(let x=Math.max(x0,Math.ceil(cx-2));x<=Math.min(x1,cx+2);x++){
      const i=y*w+x,d=distance2(x,y)
      if(d>4||!valid(map,i))continue
      near.push(i)
      if(d<nearest){seed=i;nearest=d}
    }
  }
  if(seed<0)throw new MissingCentre('中心没有有效深度，请靠近物品表面重新选取')
  // The adjacent-pixel gate tolerates small disparity noise. A separate
  // seed gate prevents a sequence of small steps from drifting onto another plane.
  const step=Math.max(.018,.03*z[seed])
  const span=Math.max(.05,.07*z[seed])
  // Only the immediate neighbourhood can contradict a supported centre.
  // The outer ring may already be background for a small object.
  const inner=near.filter(i=>distance2(i%w,Math.floor(i/w))<=2)
  const evidence=inner.length>=3?inner:near
  const conflicts=evidence.filter(i=>Math.abs(z[i]-z[seed])>span).length
  if(conflicts>=2 && conflicts*4>=evidence.length)
    throw Error('中心跨越不同深度，请避开物品边界')

  const queue=new Int32Array((x1-x0+1)*(y1-y0+1))
  const seen=new Uint8Array(z.length)
  queue[0]=seed
  seen[seed]=1
  let count=1
  function visit(next:number,i:number){
    if(seen[next]||!valid(map,next)||Math.abs(z[next]-z[i])>step||Math.abs(z[next]-z[seed])>span)return
    seen[next]=1
    queue[count++]=next
  }
  for(let k=0;k<count;k++){
    const i=queue[k],x=i%w,y=Math.floor(i/w)
    if(x>x0)visit(i-1,i)
    if(x<x1)visit(i+1,i)
    if(y>y0)visit(i-w,i)
    if(y<y1)visit(i+w,i)
  }
  const centre=near.filter(i=>seen[i])
  if(count<4||centre.length<3)throw Error('中心附近的有效深度太少，请重新选取')
  const xs=centre.map(i=>i%w),ys=centre.map(i=>Math.floor(i/w))
  const left=Math.min(...xs),right=Math.max(...xs),top=Math.min(...ys),bottom=Math.max(...ys)
  if(left===right||top===bottom)throw Error('深度支持过窄，请选择物品内部的表面')
  // For a missing centre, do not borrow a surface solely from one side.
  if(nearest>0&&!surrounds(centre,w,cx,cy))
    throw Error('中心位于深度边界，请向物品内部移动')

  let chosen=seed
  if(to){
    // A median is used for ranking only. XYZ and Z must come from one real
    // sample near the centre, not from independent averages or interpolations.
    const values=new Float32Array(count)
    for(let k=0;k<count;k++)values[k]=z[queue[k]]
    const median=values.sort()[Math.floor(count/2)]
    let best=Infinity
    for(const i of centre){
      const score=Math.abs(z[i]-median)/step+distance2(i%w,Math.floor(i/w))/8
      if(score<best){best=score;chosen=i}
    }
  }
  const hit=depthAt(map,{x:chosen%w,y:Math.floor(chosen/w)})
  if(!hit)throw Error('所选位置没有有效深度')
  return {...hit,support:count}
}

/** Box-only fallback for an unmeasured centre on a contrasting opaque face.
 * Colour only selects measured pixels. It cannot supply, fill or correct Z.
 */
export function sampleBoxSurface(map:DepthMap,from:GridPoint,to:GridPoint,rgba:Uint8ClampedArray):DepthSample {
  if(!contains(map,from)||!contains(map,to)||rgba.length!==4*map.z.length)
    throw Error('选框或原图与深度图不匹配')
  const {width:w,z}=map
  const x0=Math.min(from.x,to.x),x1=Math.max(from.x,to.x)
  const y0=Math.min(from.y,to.y),y1=Math.max(from.y,to.y)
  if(x1-x0<8||y1-y0<8)throw Error('选框太小，请包含目标和一圈背景')
  const cx=(x0+x1)/2,cy=(y0+y1)/2
  const seed=Math.floor(cy)*w+Math.floor(cx)
  const region=new Uint8Array(z.length)
  const background:number[]=[]
  let border=0,contrast=0
  for(let y=y0;y<=y1;y++)for(let x=x0;x<=x1;x++){
    const i=y*w+x
    // Never override a direct reading, even when it failed the edge checks.
    if((x-cx)**2+(y-cy)**2<=4&&valid(map,i))throw Error('中心附近已有深度，请避开边界重新选取')
    if(rgba[4*i+3]!==255)throw Error('不可使用透明区域估算深度')
    const difference=(rgba[4*i]-rgba[4*seed])**2+(rgba[4*i+1]-rgba[4*seed+1])**2+
      (rgba[4*i+2]-rgba[4*seed+2])**2
    if(difference<=48**2)region[i]=1
    if(x===x0||x===x1||y===y0||y===y1){
      border++
      if(difference>=65**2){
        contrast++
        if(valid(map,i))background.push(z[i])
      }
    }
  }
  if(contrast<border*.7)throw Error('中心与背景色差不足，请将目标放在框中间')

  // Remove the one-pixel mixed rim before flood fill. Same-colour islands
  // in the background and streaks joined by a thin bridge cannot contribute.
  const queue=new Int32Array((x1-x0+1)*(y1-y0+1))
  let count=0
  function visit(i:number){
    if(region[i]!==1)return
    const x=i%w,y=Math.floor(i/w)
    if(x===x0||x===x1||y===y0||y===y1)throw Error('选框中心连到边缘，请让目标周围保留一圈背景')
    for(let a=-1;a<=1;a++)for(let b=-1;b<=1;b++)if(!region[i+a*w+b])return
    region[i]=2
    queue[count++]=i
  }
  visit(seed)
  for(let k=0;k<count;k++){
    const i=queue[k]
    visit(i-1);visit(i+1);visit(i-w);visit(i+w)
  }
  const fail='框内同色表面的有效深度不足，请将物品放在框中间'
  if(count<25)throw Error(fail)
  const candidates:number[]=[]
  for(let k=0;k<count;k++){
    const i=queue[k]
    if(!valid(map,i))continue
    // Ignore isolated disparity speckles. Only a nearby measured pixel of
    // the same layer and component can corroborate a reading.
    const tolerance=Math.max(.018,.03*z[i])
    const supported=[i-1,i+1,i-w,i+w].some(j=>
      region[j]===2&&valid(map,j)&&Math.abs(z[j]-z[i])<=tolerance)
    if(supported)candidates.push(i)
  }
  if(candidates.length<Math.max(6,count*.01))throw Error(fail)
  candidates.sort((i,j)=>z[i]-z[j])
  const median=z[candidates[Math.floor(candidates.length/2)]]
  const span=Math.max(.05,.07*median)
  if(z[candidates[candidates.length-1]]-z[candidates[0]]>span)
    throw Error('同色区域内存在多个深度层，请避开遮挡')
  if(background.length>=4&&background.filter(d=>d<=median+span/2).length>=background.length/2)
    throw Error('无法将同色表面与背景深度分开，请重新框选')

  if(!surrounds(candidates,w,cx,cy))throw Error(fail)
  let chosen=seed,best=Infinity
  for(const i of candidates){
    const x=i%w,y=Math.floor(i/w)
    const score=Math.abs(z[i]-median)/span+((x-cx)/(x1-x0))**2+((y-cy)/(y1-y0))**2
    if(score<best){chosen=i;best=score}
  }
  const hit=depthAt(map,{x:chosen%w,y:Math.floor(chosen/w)})
  if(!hit)throw Error(fail)
  return {...hit,support:candidates.length}
}
