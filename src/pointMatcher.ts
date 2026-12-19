import type {CameraId, XYZ} from './protocol'
import type {Pixel} from './triangulate'

export type Lens={
  model:string
  K:number[][]
  D:number[]
  image_size:[number,number]
  T_base_camera:number[][]
}
type UV=[number,number]
const cameras:CameraId[]=['head_left','head_right','wrist_left','wrist_right']
const invalid='四路相机标定无效或与图像尺寸不符'
const minCentreStd=4
const noDetail='无可靠共视细节'
const repeated='相似纹理过多'
const epipolarMismatch='双目极线偏差过大'
const occluded='中心被遮挡或周围纹理不一致'
const weak='纹理不足'
const outOfView='选点靠近边缘或超出镜头有效范围'
const dot=(a:XYZ,b:XYZ)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
const sub=(a:XYZ,b:XYZ):XYZ=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]]
const addScaled=(a:XYZ,b:XYZ,s:number):XYZ=>[a[0]+b[0]*s,a[1]+b[1]*s,a[2]+b[2]*s]
function unit(a:XYZ):XYZ {
  const n=Math.hypot(...a)
  if(!(n>1e-8))throw Error(outOfView)
  return [a[0]/n,a[1]/n,a[2]/n]
}
function numbers(a:number[],n:number) {
  return Array.isArray(a)&&a.length===n&&a.every(Number.isFinite)
}
function matrix(a:number[][],n:number) {
  return Array.isArray(a)&&a.length===n&&a.every(row=>numbers(row,n))
}

export class Projection {
  readonly origin:XYZ
  readonly right:XYZ
  readonly down:XYZ
  readonly axis:XYZ
  readonly fish:boolean
  readonly k:number[][]
  readonly d:number[]
  readonly w:number
  readonly h:number

  constructor(id:CameraId,lens:Lens) {
    if(!lens||!numbers(lens.image_size,2))throw Error(invalid)
    const {K:k,D:d,T_base_camera:t,image_size:[w,h]}=lens
    const fish=id.startsWith('wrist')
    if(lens.model!==(fish?'opencv_fisheye_equidistant_4d':'opencv_pinhole_rational_8d')||
       !Number.isInteger(w)||!Number.isInteger(h)||Math.min(w,h)<64||Math.max(w,h)>4096||
       !matrix(k,3)||!matrix(t,4)||!numbers(d,fish?4:8)||d.some(v=>Math.abs(v)>20)||
       k[0][0]<=w/8||k[0][0]>=2*w||k[1][1]<=h/8||k[1][1]>=2*h||
       k[0][2]<=0||k[0][2]>=w||k[1][2]<=0||k[1][2]>=h||
       k[0][1]||k[1][0]||k[2][0]||k[2][1]||k[2][2]!==1||
       t[3][0]||t[3][1]||t[3][2]||t[3][3]!==1)throw Error(invalid)
    const column=(j:number):XYZ=>[t[0][j],t[1][j],t[2][j]]
    this.origin=column(3)
    const x=this.right=column(0), y=this.down=column(1), z=this.axis=column(2)
    const cross:XYZ=[x[1]*y[2]-x[2]*y[1],x[2]*y[0]-x[0]*y[2],x[0]*y[1]-x[1]*y[0]]
    if(Math.hypot(...this.origin)>3||Math.hypot(...sub(cross,z))>1e-6||
       Math.abs(dot(x,y))>1e-6||[x,y,z].some(a=>Math.abs(dot(a,a)-1)>1e-6))throw Error(invalid)
    this.k=k
    this.d=d
    this.fish=fish
    this.w=w
    this.h=h
  }

  // Local camera axes are OpenCV optical coordinates. Reuse the output
  // vector during a depth sweep to avoid an allocation for every sample.
  project(x:number,y:number,z:number,uv:UV){
    if(!(z>.01))return false
    x/=z
    y/=z
    const r2=x*x+y*y, d=this.d
    let u:number,v:number
    if(this.fish){
      const r=Math.sqrt(r2),theta=Math.atan(r),t=theta*theta
      if(theta>=85*Math.PI/180)return false
      const scale=r===0?1:theta*(1+t*(d[0]+t*(d[1]+t*(d[2]+t*d[3]))))/r
      u=x*scale
      v=y*scale
    }else{
      const denom=1+r2*(d[5]+r2*(d[6]+r2*d[7]))
      if(denom<=.1)return false
      const scale=(1+r2*(d[0]+r2*(d[1]+r2*d[4])))/denom
      u=x*scale+2*d[2]*x*y+d[3]*(r2+2*x*x)
      v=y*scale+2*d[3]*x*y+d[2]*(r2+2*y*y)
    }
    uv[0]=this.k[0][0]*u+this.k[0][2]
    uv[1]=this.k[1][1]*v+this.k[1][2]
    return uv[0]>=0&&uv[1]>=0&&uv[0]<this.w-1&&uv[1]<this.h-1
  }

  // Numerically invert the same lens used for projection. Reject singular
  // regions and folds instead of returning an unverified bearing.
  bearing(u:number,v:number):XYZ {
    if(!Number.isFinite(u)||!Number.isFinite(v)||u<0||v<0||u>=this.w||v>=this.h)throw Error(outOfView)
    const dx=(u-this.k[0][2])/this.k[0][0],dy=(v-this.k[1][2])/this.k[1][1]
    let x=dx,y=dy
    const uv:UV=[0,0], d=this.d
    for(let i=0;i<40;i++){
      const r2=x*x+y*y
      if(this.fish){
        const rd=Math.hypot(dx,dy)
        if(rd===0)break
        const theta=Math.atan(Math.sqrt(r2)),t=theta*theta
        const value=theta*(1+t*(d[0]+t*(d[1]+t*(d[2]+t*d[3]))))
        const slope=1+t*(3*d[0]+t*(5*d[1]+t*(7*d[2]+9*t*d[3])))
        if(slope<1e-6)throw Error(outOfView)
        const next=theta-(value-rd)/slope
        if(next<0||next>=Math.PI/2)throw Error(outOfView)
        const scale=Math.tan(next)/rd
        x=dx*scale
        y=dy*scale
      }else{
        const scale=(1+r2*(d[5]+r2*(d[6]+r2*d[7])))/(1+r2*(d[0]+r2*(d[1]+r2*d[4])))
        if(!(scale>0))throw Error(outOfView)
        const xy=x*y
        x=(dx-2*d[2]*xy-d[3]*(r2+2*x*x))*scale
        y=(dy-2*d[3]*xy-d[2]*(r2+2*y*y))*scale
      }
      if(this.project(x,y,1,uv)&&Math.abs(u-uv[0])+Math.abs(v-uv[1])<1e-6)break
    }
    if(!this.project(x,y,1,uv)||Math.hypot(uv[0]-u,uv[1]-v)>=.1)throw Error(outOfView)
    return addScaled(addScaled(this.axis,this.right,x),this.down,y)
  }

  local(a:XYZ):XYZ {return [dot(a,this.right),dot(a,this.down),dot(a,this.axis)]}
  pixel(point:XYZ):UV {
    const [x,y,z]=this.local(sub(point,this.origin))
    const uv:UV=[0,0]
    if(!this.project(x,y,z,uv))throw Error(outOfView)
    return uv
  }
}

type PracticeGeometry={
  width:number,height:number,
  ray:(camera:CameraId,u:number,v:number)=>{origin:XYZ,direction:XYZ},
  project:(camera:CameraId,world:XYZ)=>UV
}

// Sample the calibrated ray at inverse-depth intervals. The curve guides
// a second observation; it is not an observation or a depth estimate.
export function headGuide(seed:Pixel,lenses:Record<CameraId,Lens>|null,demo?:PracticeGeometry|null){
  const {camera,u,v}=seed
  if(camera!=='head_left'&&camera!=='head_right')return null
  const peer:CameraId=camera==='head_left'?'head_right':'head_left'
  try {
    let origin:XYZ, direction:XYZ, w:number, h:number, project:(xyz:XYZ)=>UV
    if(lenses){
      const first=new Projection(camera,lenses[camera]),other=new Projection(peer,lenses[peer])
      origin=first.origin
      direction=unit(first.bearing(u,v))
      w=other.w
      h=other.h
      project=xyz=>other.pixel(xyz)
    }else if(demo){
      const ray=demo.ray(camera,u,v)
      origin=ray.origin
      direction=ray.direction
      w=demo.width
      h=demo.height
      project=xyz=>demo.project(peer,xyz)
    }else return null
    const segments:UV[][]=[]
    let segment:UV[]=[]
    for(let i=0;i<=192;i++){
      const range=1/(1/3+(1/.18-1/3)*i/192)
      try {
        const q=project(addScaled(origin,direction,range))
        if(q[0]>=0&&q[1]>=0&&q[0]<w&&q[1]<h){segment.push(q);continue}
      }catch{ /* Stop at a lens boundary instead of joining across it. */ }
      if(segment.length>1)segments.push(segment)
      segment=[]
    }
    if(segment.length>1)segments.push(segment)
    return segments.length?{camera:peer,segments}:null
  }catch{return null}
}

class View extends Projection {
  readonly pixels:Uint8Array
  constructor(id:CameraId,lens:Lens,pixels:Uint8Array) {
    super(id,lens)
    if(!(pixels instanceof Uint8Array)||pixels.length!==this.w*this.h)throw Error(invalid)
    this.pixels=pixels
  }
  sample(u:number,v:number){
    const x=Math.floor(u), y=Math.floor(v), a=u-x, b=v-y
    const i=y*this.w+x, k=i+this.w, p=this.pixels
    return (1-b)*((1-a)*p[i]+a*p[i+1])+b*((1-a)*p[k]+a*p[k+1])
  }
}

// Reproject a small textured plane along the source ray into the other
// camera. Its projected size and distortion vary with both pose and range.
function patch(source:View,other:View,[u,v]:UV,normal:XYZ,radius:number,step:number){
  const ray=unit(source.bearing(u,v))
  const offset=other.local(sub(source.origin,other.origin))
  const directions:XYZ[]=[], values:number[]=[]
  const projection=dot(ray,normal)
  for(let y=-radius;y<=radius;y+=step)for(let x=-radius;x<=radius;x+=step){
    const r=source.bearing(u+x,v+y), denom=dot(r,normal)
    if(denom<.1)throw Error(outOfView)
    const scale=projection/denom
    directions.push(other.local([r[0]*scale,r[1]*scale,r[2]*scale]))
    values.push(source.sample(u+x,v+y))
  }
  const uv:UV=[0,0]
  // Zero-mean normalized cross-correlation. Do not score partial patches.
  function score(range:number,du=0,dv=0){
    let a=0,b=0,aa=0,bb=0,ab=0
    for(let i=0;i<values.length;i++){
      const r=directions[i]
      if(!other.project(offset[0]+range*r[0],offset[1]+range*r[1],offset[2]+range*r[2],uv))return -1
      const u=uv[0]+du,v=uv[1]+dv
      if(u<0||v<0||u>=other.w-1||v>=other.h-1)return -1
      const x=values[i],y=other.sample(u,v)
      a+=x
      b+=y
      aa+=x*x
      bb+=y*y
      ab+=x*y
    }
    const n=values.length
    return (ab-a*b/n)/Math.sqrt(Math.max(1,(aa-a*a/n)*(bb-b*b/n)))
  }
  const mean=values.reduce((a,b)=>a+b)/values.length
  const std=Math.sqrt(values.reduce((a,b)=>a+(b-mean)**2,0)/values.length)
  return {score,std,ray}
}

// In an unrectified image the epipolar curve can be tilted or bent.
// Compute its perpendicular in the target image at the current range.
function curveNormal(source:View,other:View,ray:XYZ){
  const start=other.local(sub(source.origin,other.origin)), dir=other.local(ray)
  const a:UV=[0,0],b:UV=[0,0]
  function project(t:number,uv:UV){
    return other.project(start[0]+dir[0]*t,start[1]+dir[1]*t,start[2]+dir[2]*t,uv)
  }
  return (range:number,perp:UV)=>{
    if(!project(range,a)||!project(range+.001,b))return false
    const dx=b[0]-a[0],dy=b[1]-a[1],len=Math.hypot(dx,dy)
    if(len<1e-6)return false
    perp[0]=-dy/len
    perp[1]=dx/len
    return true
  }
}

type Sweep={point:XYZ,range:number,observed:UV,du:number,dv:number}
function sweep(source:View,other:View,pixel:UV,normal:XYZ,coarse:true):boolean
function sweep(source:View,other:View,pixel:UV,normal:XYZ):Sweep
function sweep(source:View,other:View,pixel:UV,normal:XYZ,coarse=false){
  const {ray,std,score}=patch(source,other,pixel,normal,10,coarse?4:2)
  if(!coarse&&std<6)throw Error(weak)
  const baseline=sub(other.origin,source.origin)
  const along=dot(baseline,ray),perp=Math.hypot(...addScaled(baseline,ray,-along))
  if(perp<.02)throw Error('视差不足')
  // Uniform angular increments in the second view. The law of sines
  // gives the corresponding distance along the first ray.
  const lo=Math.max(.015,Math.atan2(perp,3-along))
  const hi=Math.min(2,Math.atan2(perp,(source.fish ? .07 : .18)-along))
  const count=Math.min(4096,Math.ceil((hi-lo)*Math.max(other.k[0][0],other.k[1][1])*1.6))
  if(count<8)throw Error(outOfView)
  const step=(hi-lo)/count,scores=new Float64Array(count+1)
  const headPair=!source.fish&&!other.fish
  const perpendicular=curveNormal(source,other,ray), cross:UV=[0,0]
  const distance=(t:number)=>along+perp/Math.tan(t)
  let best=0,shift=0
  for(let i=0;i<=count;i+=coarse?2:1){
    const range=distance(lo+i*step)
    let peak=score(range), offset=0
    if(headPair&&peak!==-1&&perpendicular(range,cross)){
      for(const side of [-1,1]){
        const value=score(range,cross[0]*side,cross[1]*side)
        if(value>peak){peak=value;offset=side}
      }
    }
    if(coarse&&peak>.62)return true
    scores[i]=peak
    if(peak>scores[best]){best=i;shift=offset}
  }
  if(coarse)return false
  const peak=scores[best]
  if(best===0||best===count||peak<.78)throw Error(noDetail)
  for(let i=0;i<=count;i++)if(Math.abs(i-best)>6&&scores[i]>peak-.08)throw Error(repeated)
  const centre=lo+best*step
  if(headPair&&!perpendicular(distance(centre),cross))throw Error(outOfView)
  const at=(t:number,d=shift)=>score(distance(t),cross[0]*d,cross[1]*d)
  const a=at(centre-step),b=at(centre+step),curvature=2*peak-a-b
  if(Math.min(a,b)<=-1||curvature<.005)throw Error('匹配峰值不明确')
  let theta=centre+.5*(b-a)/curvature*step
  if(headPair){
    // Refine orthogonally before subpixel depth fitting. Reject a peak
    // still improving outside the original 1.5 px reprojection bound.
    let refined=at(theta)
    for(let d=-1.5;d<=1.5;d+=.25){
      const value=at(theta,d)
      if(value>refined){shift=d;refined=value}
    }
    if(Math.abs(shift)===1.5&&at(theta,Math.sign(shift)*2)>refined+.005)
      throw Error(epipolarMismatch)
  }
  const delta=step/4
  const l=at(theta-delta),m=at(theta),r=at(theta+delta)
  if(m<Math.max(l,r))theta+=r>l?delta:-delta
  else if(2*m-l-r>1e-6)theta+=.5*(r-l)/(2*m-l-r)*delta
  const range=distance(theta),point=addScaled(source.origin,ray,range),observed=other.pixel(point)
  const du=cross[0]*shift,dv=cross[1]*shift
  observed[0]+=du
  observed[1]+=dv
  return {point,range,observed,du,dv}
}

function planeNormals(source:View,other:View,pixel:UV):XYZ[]{
  const axis=source.fish===other.fish?unit(addScaled(source.axis,other.axis,1)):
    (source.fish?other.axis:source.axis)
  if(source.fish||other.fish)return [axis]
  // A patch on a work surface is foreshortened, especially off axis.
  // Keep one world-space normal for both the forward and reverse match.
  const normals=[axis], ray=unit(source.bearing(...pixel))
  const horizontal:XYZ=[0,0,Math.sign(ray[2])]
  for(const n of [ray,horizontal]){
    if(dot(ray,n)>.1&&normals.every(prev=>dot(n,prev)<.998))normals.push(n)
  }
  return normals
}

function triangulate(source:View,other:View,pixel:UV){
  const verified:ReturnType<typeof matchPlane>[]=[]
  for(const normal of planeNormals(source,other,pixel)){
    let match
    try {match=matchPlane(source,other,pixel,normal)}
    catch(error){
      // An alternate plane cannot rescue an explicit rejection. Once a
      // hypothesis has passed, test the remaining planes for rivals only.
      if(!(error instanceof Error)||(!verified.length&&error.message!==noDetail))throw error
      continue
    }
    for(const prev of verified){
      if(Math.abs(prev.range-match.range)>.02||
         Math.hypot(prev.observed[0]-match.observed[0],prev.observed[1]-match.observed[1])>1.5)
        throw Error(repeated)
    }
    verified.push(match)
  }
  if(!verified.length)throw Error(noDetail)
  return verified[0]
}

function matchPlane(source:View,other:View,pixel:UV,normal:XYZ){
  const {point,range,observed,du,dv}=sweep(source,other,pixel,normal)
  const reverse=sweep(other,source,observed,normal)
  const back=reverse.observed
  if(Math.hypot(back[0]-pixel[0],back[1]-pixel[1])>.9||Math.hypot(...sub(point,reverse.point))>.02)
    throw Error('双向匹配不一致')
  const centre=patch(source,other,pixel,normal,3,1)
  if(centre.std<minCentreStd||centre.score(range,du,dv)<.7||patch(source,other,pixel,normal,20,1).score(range,du,dv)<.7)
    throw Error(occluded)
  return {point,range,observed}
}

// Shi–Tomasi response on a 5×5 patch. A strong gradient in just one
// direction is an edge, not an unambiguous two-dimensional landmark.
function corner(view:View,u:number,v:number){
  const {pixels:p,w}=view
  let xx=0,yy=0,xy=0
  for(let j=-2;j<=2;j++)for(let i=-2;i<=2;i++){
    const index=(v+j)*w+u+i
    const x=p[index+1]-p[index-1], y=p[index+w]-p[index-w]
    xx+=x*x
    yy+=y*y
    xy+=x*y
  }
  return (xx+yy-Math.hypot(xx-yy,2*xy))/50
}

function candidates(view:View,seed?:Pixel){
  const {w,h}=view
  const x=seed?.u??w/2,y=seed?.v??h/2
  const radius=seed?Math.min(24,Math.ceil(w*.01)):Math.hypot(w,h)/2
  // Keep the strongest response per tile, to spend a bounded number of
  // expensive stereo searches on spatially distinct details.
  const stride=seed?1:Math.ceil(Math.max(w,h)/400)
  const cell=seed?Math.max(2,Math.ceil(radius/3)):Math.max(8,Math.ceil(Math.max(w,h)/16))
  const best=new Map<number,{u:number,v:number,score:number}>()
  for(let v=Math.max(20,Math.ceil(y-radius));v<=Math.min(h-22,y+radius);v+=stride){
    for(let u=Math.max(20,Math.ceil(x-radius));u<=Math.min(w-22,x+radius);u+=stride){
      const r2=((u-x)**2+(v-y)**2)/(radius*radius)
      if(r2>1)continue
      const strength=corner(view,u,v)
      if(strength<144)continue
      const score=strength/(1+6*r2)
      const tile=Math.floor(v/cell)*w+Math.floor(u/cell)
      if(score>(best.get(tile)?.score??0))best.set(tile,{u,v,score})
    }
  }
  const shortlist=[]
  for(const c of [...best.values()].sort((a,b)=>b.score-a.score)){
    // A sharp corner near a lens pole can never pass the context test.
    try {
      view.bearing(c.u,c.v)
      for(const dx of [-20,20])for(const dy of [-20,20])view.bearing(c.u+dx,c.v+dy)
    } catch {continue}
    shortlist.push(c)
    if(shortlist.length===(seed?6:24))break
  }
  return shortlist
}

function flatCentre(view:View,u:number,v:number){
  let sum=0,squared=0
  for(let y=v-3;y<=v+3;y++)for(let x=u-3;x<=u+3;x++){
    const value=view.sample(x,y)
    sum+=value
    squared+=value*value
  }
  return squared/49-(sum/49)**2<minCentreStd**2
}

export class PointMatcher {
  private views=new Map<CameraId,View>()

  constructor(lenses:Record<CameraId,Lens>,images:Record<CameraId,Uint8Array>){
    for(const id of cameras)this.views.set(id,new View(id,lenses?.[id],images?.[id]))
    const left=this.view('head_left'),right=this.view('head_right')
    const base=sub(right.origin,left.origin),distance=Math.hypot(...base)
    if(distance<.08||distance>.16||dot(base,left.right)<.95*distance||dot(left.axis,right.axis)<.95)
      throw Error(invalid)
  }

  private view(id:CameraId){
    const view=this.views.get(id)
    if(!view)throw Error('请选择有效相机')
    return view
  }
  ray(camera:CameraId,u:number,v:number):{origin:XYZ,direction:XYZ}{
    const view=this.view(camera)
    return {origin:[...view.origin],direction:unit(view.bearing(u,v))}
  }
  project(camera:CameraId,world:XYZ):UV {
    if(!numbers(world,3))throw Error(outOfView)
    return this.view(camera).pixel(world)
  }
  // Screen additional scene-wide candidates with sparse samples. A hit is
  // only a reason to run the full bidirectional checks against every camera.
  private plausible(source:View,pixel:UV){
    for(const other of this.views.values()){
      if(source===other)continue
      try {
        for(const normal of planeNormals(source,other,pixel)){
          if(sweep(source,other,pixel,normal,true))return true
        }
      }catch {continue}
    }
    return false
  }
  private match(camera:CameraId,u:number,v:number) {
    const source=this.view(camera)
    source.bearing(u,v)
    const matches=[], failures:string[]=[]
    for(const [key,other] of this.views){
      if(other===source)continue
      try {matches.push({...triangulate(source,other,[u,v]),camera:key})}
      catch(error){if(error instanceof Error)failures.push(error.message)}
    }
    if(!matches.length){
      if(failures.includes(repeated))throw Error('出现多个相似特征，请避开重复图案')
      if(failures.includes(epipolarMismatch))throw Error('双目极线偏差过大，请换点或核对标定')
      if(failures.includes(occluded))throw Error('中心或周围细节不一致，请避开遮挡和轮廓')
      if(failures.length&&failures.every(reason=>reason===weak))throw Error('纹理不足，请选择清晰的角点')
      throw Error('无法可靠匹配，请选择至少两个镜头可见的清晰细节')
    }
    // All estimates lie on the same source ray. Reject conflicting depths.
    const sorted=matches.slice().sort((a,b)=>a.range-b.range)
    const first=sorted[0],last=sorted[sorted.length-1]
    if(last.range-first.range>.02)throw Error('多视角测量不一致，请重新选点')
    const target=matches.length===2?addScaled(first.point,sub(last.point,first.point),.5):
      sorted[Math.floor(sorted.length/2)].point
    const marks=[{camera,u,v},...matches.map(({camera,observed:[u,v]})=>({camera,u,v}))]
    return {target,marks}
  }
  point(camera:CameraId,u:number,v:number):XYZ {
    return this.match(camera,u,v).target
  }
  private confirmed(camera:CameraId,u:number,v:number){
    const result=this.match(camera,u,v)
    // Only mark observed, reverse-checked matches. Reprojection of the
    // consensus depth must also agree with the independently matched pixels.
    for(const p of result.marks){
      const [x,y]=this.project(p.camera,result.target)
      if(Math.hypot(p.u-x,p.v-y)>1.5)throw Error('多视角特征位置不一致，请重新选点')
    }
    return result
  }
  feature(seed?:CameraId|Pixel):{target:XYZ,marks:Pixel[]} {
    if(seed===null)throw Error(outOfView)
    const click=typeof seed==='object'?seed:undefined
    const sources=seed===undefined?cameras:[typeof seed==='string'?seed:seed.camera]
    const deadline=performance.now()+900
    let searched=0
    for(const camera of sources){
      const source=this.view(camera)
      if(click){
        const {u,v}=click
        source.bearing(u,v)
        if(u<20||v<20||u>=source.w-21||v>=source.h-21)throw Error(outOfView)
        // Never silently move a textured but ambiguous or occluded click
        // to a nearby background detail. Only flat centres may snap.
        if(!flatCentre(source,u,v))return this.confirmed(camera,u,v)
      }
      let selected:{target:XYZ,marks:Pixel[]}|undefined
      let near=Infinity,far=-Infinity
      const shortlist=candidates(source,click)
      for(const [rank,{u,v}] of shortlist.entries()){
        if(performance.now()>deadline)throw Error('自动搜索超时，请放大目标后选点')
        searched++
        if(!click&&rank>=2&&!this.plausible(source,[u,v]))continue
        let result
        try {result=this.confirmed(camera,u,v)}
        catch {continue}
        if(!click)return result
        // A flat click between two surfaces has no unique depth. Check
        // all shortlisted corners before snapping to the strongest one.
        const depth=dot(sub(result.target,source.origin),source.axis)
        near=Math.min(near,depth)
        far=Math.max(far,depth)
        if(far-near>.02)throw Error('附近存在不同深度，请靠近目标上的清晰特征')
        selected??=result
      }
      if(selected)return selected
    }
    if(!searched)throw Error('有效区域内缺少清晰角点，请选择纹理更丰富的区域')
    throw Error(click?'附近没有可靠的共视特征，请点击清晰的角点':'未找到可靠的共视特征，请在目标附近点选')
  }
}
