import type {CameraId, XYZ} from './protocol'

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

class View {
  readonly origin:XYZ
  readonly right:XYZ
  readonly down:XYZ
  readonly axis:XYZ
  readonly fish:boolean
  readonly k:number[][]
  readonly d:number[]
  readonly w:number
  readonly h:number
  readonly pixels:Uint8Array

  constructor(id:CameraId,lens:Lens,pixels:Uint8Array) {
    if(!lens||!numbers(lens.image_size,2))throw Error(invalid)
    const {K:k,D:d,T_base_camera:t,image_size:[w,h]}=lens
    const fish=id.startsWith('wrist')
    if(lens.model!==(fish?'opencv_fisheye_equidistant_4d':'opencv_pinhole_rational_8d')||
       !Number.isInteger(w)||!Number.isInteger(h)||Math.min(w,h)<64||Math.max(w,h)>4096||
       !(pixels instanceof Uint8Array)||pixels.length!==w*h||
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
    this.pixels=pixels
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
  function score(range:number){
    let a=0,b=0,aa=0,bb=0,ab=0
    for(let i=0;i<values.length;i++){
      const r=directions[i]
      if(!other.project(offset[0]+range*r[0],offset[1]+range*r[1],offset[2]+range*r[2],uv))return -1
      const x=values[i],y=other.sample(uv[0],uv[1])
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

function sweep(source:View,other:View,pixel:UV,normal:XYZ){
  const {ray,std,score}=patch(source,other,pixel,normal,10,2)
  if(std<6)throw Error('纹理不足')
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
  let best=0
  for(let i=0;i<=count;i++){
    scores[i]=score(along+perp/Math.tan(lo+i*step))
    if(scores[i]>scores[best])best=i
  }
  const peak=scores[best]
  if(best===0||best===count||peak<.78)throw Error('无可靠共视细节')
  for(let i=0;i<=count;i++)if(Math.abs(i-best)>6&&scores[i]>peak-.08)throw Error('相似纹理过多')
  const a=scores[best-1],b=scores[best+1],curvature=2*peak-a-b
  if(Math.min(a,b)<=-1||curvature<.005)throw Error('匹配峰值不明确')
  // A fractional click may put the best score between coarse candidates.
  // Re-sample the immediate neighbourhood before fitting the final peak.
  let theta=lo+(best+.5*(b-a)/curvature)*step
  const delta=step/4
  const at=(t:number)=>score(along+perp/Math.tan(t))
  const l=at(theta-delta),m=at(theta),r=at(theta+delta)
  if(m<Math.max(l,r))theta+=r>l?delta:-delta
  else if(2*m-l-r>1e-6)theta+=.5*(r-l)/(2*m-l-r)*delta
  const range=along+perp/Math.tan(theta)
  return {point:addScaled(source.origin,ray,range),range}
}

function triangulate(source:View,other:View,pixel:UV){
  const normal=source.fish===other.fish?unit(addScaled(source.axis,other.axis,1)):
    (source.fish?other.axis:source.axis)
  const {point,range}=sweep(source,other,pixel,normal)
  const reverse=sweep(other,source,other.pixel(point),normal)
  const back=source.pixel(reverse.point)
  if(Math.hypot(back[0]-pixel[0],back[1]-pixel[1])>.9||Math.hypot(...sub(point,reverse.point))>.02)
    throw Error('双向匹配不一致')
  const centre=patch(source,other,pixel,normal,3,1)
  if(centre.std<4||centre.score(range)<.7||patch(source,other,pixel,normal,20,1).score(range)<.7)
    throw Error('中心被遮挡或周围纹理不一致')
  return {point,range}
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
  point(camera:CameraId,u:number,v:number):XYZ {
    const source=this.view(camera)
    source.bearing(u,v)
    const matches=[]
    for(const other of this.views.values()){
      if(other===source)continue
      try {matches.push(triangulate(source,other,[u,v]))}
      catch {continue}
    }
    if(!matches.length)throw Error('无法可靠匹配，请选择至少两个镜头可见的清晰细节')
    // All estimates lie on the same source ray. Reject conflicting depths.
    matches.sort((a,b)=>a.range-b.range)
    const first=matches[0],last=matches[matches.length-1]
    if(last.range-first.range>.02)throw Error('多视角测量不一致，请重新选点')
    if(matches.length===2)return addScaled(first.point,sub(last.point,first.point),.5)
    return matches[Math.floor(matches.length/2)].point
  }
}
