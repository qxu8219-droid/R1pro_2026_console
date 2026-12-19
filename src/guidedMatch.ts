import type {CameraId, XYZ} from './protocol'
import type {Pixel} from './triangulate'

type Geometry={
  ray:(camera:CameraId,u:number,v:number)=>{origin:XYZ,direction:XYZ}
  project:(camera:CameraId,world:XYZ)=>[number,number]
}
type Frame={data:Uint8Array,w:number,h:number}
const dot=(a:XYZ,b:XYZ)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]

function sample({data,w,h}:Frame,x:number,y:number) {
  if(!(x>=0&&x<w-1&&y>=0&&y<h-1))return NaN
  const u=Math.floor(x),v=Math.floor(y),a=x-u,b=y-v,i=v*w+u
  return (1-b)*((1-a)*data[i]+a*data[i+1])+b*((1-a)*data[i+w]+a*data[i+w+1])
}

// The common perpendicular gives the nearest points on the two sight lines.
// Its midpoint is used only to check the resolved pair, never as image evidence.
function intersection(g:Geometry,a:Pixel,b:Pixel){
  const {origin:o,direction:d}=g.ray(a.camera,a.u,a.v)
  const {origin:p,direction:e}=g.ray(b.camera,b.u,b.v)
  const base:XYZ=[p[0]-o[0],p[1]-o[1],p[2]-o[2]]
  const cos=dot(d,e),sin2=1-cos*cos
  if(sin2<.015**2 || Math.hypot(...base)<.02)throw Error('视差太小，请换一个特征点')
  const depth=(dot(base,d)-cos*dot(base,e))/sin2
  if(!(depth>=.18&&depth<=3))throw Error('交点超出范围，请核对左右目标记')
  const t=(cos*dot(base,d)-dot(base,e))/sin2
  if(!(t>=.18&&t<=3))throw Error('交点超出范围，请核对左右目标记')
  const midpoint:XYZ=[0,0,0]
  for(let i=0;i<3;i++)midpoint[i]=(o[i]+depth*d[i]+p[i]+t*e[i])/2
  return {o,d,depth,midpoint}
}

// The two manual hints determine a local epipolar tangent and an approximate
// range only. Return the measured peak in the peer image, not its prediction.
function search(g:Geometry,a:Pixel,b:Pixel,left:Frame,right:Frame,normal:XYZ){
  const {o,d,depth}=intersection(g,a,b)
  const project=(r:XYZ,t:number)=>g.project(b.camera,[o[0]+t*r[0],o[1]+t*r[1],o[2]+t*r[2]])
  const [x,y]=project(d,depth), [x1,y1]=project(d,depth*1.02)
  const n=Math.hypot(x1-x,y1-y)
  if(!(n>.001))throw Error('视差太小，请换一个特征点')
  const tx=(x1-x)/n,ty=(y1-y)/n
  const radius=Math.max(6,Math.min(32,Math.ceil(right.w*.016)))
  if(Math.hypot(x-b.u,y-b.v)>radius+2)throw Error('标记偏离极线，请放大画面重选同一细节')

  // Reject tangent patches that turn edge-on or cross the plane horizon.
  const incidence=dot(d,normal)
  if(Math.abs(incidence)<.1)throw Error('局部平面与视线近似平行')
  function template(size:number,step=1){
    const offsets:number[]=[], values:number[]=[]
    let sum=0,sq=0
    for(let j=-size;j<=size;j+=step)for(let i=-size;i<=size;i+=step){
      const u=a.u+i,v=a.v+j
      const f=sample(left,u,v)
      const r=g.ray(a.camera,u,v).direction
      const denom=dot(r,normal)
      if(denom*Math.sign(incidence)<.1)throw Error('局部平面超出可测范围')
      const [px,py]=project(r,depth*incidence/denom)
      offsets.push(px-x,py-y)
      values.push(f)
      sum+=f
      sq+=f*f
    }
    const count=values.length,variance=sq-sum*sum/count
    if(!(variance>=count*(size===3?4:6)**2))throw Error('纹理不足，请点带图案的角点')
    return (u:number,v:number)=>{
      let s=0,ss=0,ab=0
      for(let i=0;i<count;i++){
        const f=sample(right,u+offsets[2*i],v+offsets[2*i+1])
        s+=f
        ss+=f*f
        ab+=f*values[i]
      }
      const score=(ab-sum*s/count)/Math.sqrt(Math.max(1,variance*(ss-s*s/count)))
      return Number.isFinite(score)?score:-1
    }
  }
  const centre=template(3), patch=template(8)
  const at=(i:number,j:number)=>patch(x+tx*i-ty*j,y+ty*i+tx*j)
  let peak=-1,along=0,across=0
  const scores=[]
  // Search the two-dimensional neighbourhood, keeping an outer guard row
  // to detect maxima beyond the admissible two-pixel calibration residual.
  for(let j=-3;j<=3;j++)for(let i=-radius-1;i<=radius+1;i++){
    const score=at(i,j)
    scores.push({i,j,score})
    if(score>peak){peak=score;along=i;across=j}
  }
  if(peak<.60||Math.abs(across)>2||Math.abs(along)>radius)
    throw Error('局部图案不一致，请重选左右目同一细节')
  for(const delta of [.5,.25,.125]){
    const x0=along,y0=across
    for(const i of [x0-delta,x0,x0+delta])for(const j of [y0-delta,y0,y0+delta]){
      const score=at(i,j)
      if(score>peak){peak=score;along=i;across=j}
    }
  }
  const u=x+tx*along-ty*across,v=y+ty*along+tx*across
  if(peak<.8||Math.abs(across)>2.25||Math.hypot(u-b.u,v-b.v)>radius)
    throw Error('两处标记偏差过大，请放大画面重选')
  if(scores.some(s=>Math.hypot(s.i-along,s.j-across)>3&&s.score>peak-.08))
    throw Error('附近存在相似图案，请换一个独特角点')
  const middle=centre(u,v),context=template(16,2)(u,v)
  if(middle<.7||context<.65)throw Error('中心被遮挡或周围纹理不一致')
  return {mark:{camera:b.camera,u,v},score:peak+middle+context}
}

export function refineHeadPair(geometry:Geometry, images:Record<CameraId,Uint8Array>,
    sizes:Record<CameraId,[number,number]>,clicks:Pixel[]):Pixel[] {
  if(clicks.length!==2||clicks[0].camera===clicks[1].camera||
     clicks.some(p=>p.camera!=='head_left'&&p.camera!=='head_right'))
    throw Error('请在头部左右目各标记一点')
  const [a,b]=clicks
  const [left,right]=clicks.map(({camera,u,v})=>{
    const data=images[camera],[w,h]=sizes[camera]
    if(!Number.isInteger(w)||!Number.isInteger(h)||data.length!==w*h||
       !(u>=16&&u<w-17&&v>=16&&v<h-17))throw Error('标记靠近画面边缘，请重选')
    return {data,w,h}
  })
  // The local surface may be frontal, facing the selected ray, or horizontal
  // in base_link. Use the same physical plane normal in both directions.
  const normals:XYZ[]=[geometry.ray(a.camera,left.w/2,left.h/2).direction,
    geometry.ray(a.camera,a.u,a.v).direction,[0,0,1]]
  const matches=[]
  let failure:unknown
  for(const [i,n] of normals.entries()){
    if(normals.slice(0,i).some(prev=>Math.abs(dot(n,prev))>1-1e-10))continue
    try {
      const {mark,score}=search(geometry,a,b,left,right,n)
      const back=search(geometry,mark,a,right,left,n)
      if(Math.hypot(back.mark.u-a.u,back.mark.v-a.v)>.9)
        throw Error('双向匹配不一致，请核对左右目标记')
      const {depth,midpoint}=intersection(geometry,a,mark)
      for(const point of [a,mark]){
        const [u,v]=geometry.project(point.camera,midpoint)
        if(Math.hypot(u-point.u,v-point.v)>1.5)throw Error('匹配点重投影偏差过大')
      }
      matches.push({mark,depth,quality:Math.min(score,back.score)})
    } catch(error){failure??=error}
  }
  if(!matches.length)throw failure
  const best=matches.sort((p,q)=>q.quality-p.quality)[0]
  const depths=matches.map(m=>m.depth)
  if(Math.max(...depths)-Math.min(...depths)>.02||
      matches.some(m=>Math.hypot(m.mark.u-best.mark.u,m.mark.v-best.mark.v)>1.5))
    throw Error('局部匹配指向不同深度，请换一个清晰角点')
  return [{...a},best.mark]
}
