import {PerspectiveCamera, Ray, Vector3} from 'three'
import type {CameraId, XYZ} from './protocol'
import type {Pixel} from './triangulate'

// Synthetic workbench in base_link, in metres. Both the artwork and picking
// use the same convex faces. No camera files, GPU context or ROS session.
const width=1000, height=800, bench=.730
const views:Record<CameraId,XYZ>={
  head_left:[.02,.06,1.36], head_right:[.02,-.06,1.36],
  wrist_left:[.31,.20,1.065], wrist_right:[.31,-.20,1.065]
}
const pieces=[
  {x:.694,y:.158,z:.865,r:.090,n:4,angle:.90,hue:218,id:'cube'},
  {x:.690,y:-.158,z:.820,r:.080,n:8,angle:.20,hue:170,id:'nut'},
  {x:.590,y:0,z:.840,r:.065,n:52,angle:0,hue:26,id:'roll'}
]
function ring(x:number,y:number,z:number,r:number,n=28,start=0){
  return Array.from({length:n},(_,i)=>{
    const a=start+i*2*Math.PI/n
    return new Vector3(x+r*Math.cos(a),y+r*Math.sin(a),z)
  })
}

function makeView(id:CameraId) {
  const camera=new PerspectiveCamera(id.startsWith('head')?35:55,width/height,.01,10)
  camera.position.fromArray(views[id])
  camera.up.set(0,0,1)
  camera.lookAt(.59,0,.84)
  camera.updateMatrixWorld()

  const faces:Vector3[][]=[]
  function project(point:Vector3){
    const {x,y}=point.clone().project(camera)
    return ((1+x)*width/2).toFixed(1)+','+((1-y)*height/2).toFixed(1)
  }
  function paint(points:Vector3[],fill:string,extra='') {
    return `<polygon points="${points.map(project).join(' ')}" fill="${fill}" ${extra}/>`
  }
  function solid(points:Vector3[],fill:string,extra='') {
    faces.push(points)
    return paint(points,fill,extra)
  }
  function line(a:Vector3,b:Vector3){
    return 'M'+project(a)+'L'+project(b)
  }
  function rectangle(x:number,y:number,dx:number,dy:number) {
    const v=(a:number,b:number)=>new Vector3(x+a,y+b,bench)
    return [v(0,0),v(dx,0),v(dx,dy),v(0,dy)]
  }
  const colors={mat:['#f2f6f9','#afc3d5'],cube:['#8ec7ff','#397fff'],roll:['#ffdd8c','#ff9836'],nut:['#79edcf','#11b4a0']}
  const gradients=Object.entries(colors).map(([name,[a,b]])=>
    `<linearGradient id="${name}" x2=".8" y2="1"><stop stop-color="${a}"/><stop offset="1" stop-color="${b}"/></linearGradient>`)
  let svg=`<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${height}" viewBox="0 0 ${width} ${height}">
    <defs>${gradients.join('')}
      <filter id="shade" x="-50%" y="-50%" width="200%" height="200%"><feGaussianBlur stdDeviation="12"/></filter>
      <pattern id="holes" width="46" height="46" patternUnits="userSpaceOnUse">
        <rect width="46" height="46" fill="#8fa1b3"/><circle cx="23" cy="23" r="3" fill="#70859c"/>
      </pattern>
    </defs>
    <rect width="100%" height="100%" fill="url(#holes)"/>`

  svg+=paint(rectangle(.32,.34,.66,-.68),'#506a85','stroke="#506a85" stroke-width="20"')
  svg+=solid(rectangle(.32,.34,.66,-.68),'url(#mat)','stroke="#fff" stroke-width="2"')
  let grid=''
  for(let j=0;j<=12;j++){
    const x=.35+.05*j, y=-.30+.05*j
    grid+=line(new Vector3(x,-.32,bench),new Vector3(x,.32,bench))
    grid+=line(new Vector3(.34,y,bench),new Vector3(.96,y,bench))
  }
  svg+=`<path d="${grid}" stroke="#647e9f" opacity=".34" stroke-width="1.6"/>`
  // Printed registration marks and outlines lie flush on the mat.
  for(const x of [.45,.85])for(const y of [-.25,.25]){
    svg+=paint(ring(x,y,bench,.019),'#344e69')
    svg+=paint(ring(x,y,bench,.013),'#eef5fc')
    svg+=paint(ring(x,y,bench,.006),'#344e69')
  }
  for(const {x,y,r,n,angle} of pieces){
    svg+=paint(ring(x+.008,y-.019,bench,r*1.12,n,angle),'#243750','opacity=".42" filter="url(#shade)"')
    svg+=paint(ring(x,y,bench,r*1.02,n,angle),'#1e3148','opacity=".46" filter="url(#shade)"')
  }
  for(const {x,y,z,r,n,angle,hue,id} of pieces){
    const top=ring(x,y,z,r,n,angle)
    const bottom=ring(x,y,bench,r,n,angle)
    for(let i=0;i<n;i++){
      const j=(i+1)%n
      const a=angle+(i+.5)*2*Math.PI/n
      const normal=new Vector3(Math.cos(a),Math.sin(a),0)
      if(normal.dot(camera.position.clone().sub(top[i]))<=0)continue
      const light=normal.dot(new Vector3(-.44,.90,0))
      const color=`hsl(${hue},${n===8?74:92}%,${(n===8?32:46)+11*light}%)`
      svg+=solid([bottom[i],bottom[j],top[j],top[i]],color,`stroke="${color}" stroke-width="1"`)
      const band=(k:number,t:number)=>bottom[k].clone().lerp(top[k],t)
      svg+=paint([band(i,.08),band(j,.08),band(j,.15),band(i,.15)],'#10243e','opacity=".23"')
      if(n===4){
        const label=(s:number,t:number)=>band(i,t).lerp(band(j,t),s)
        for(const k of [.14,.26,.38]){
          svg+=paint([label(k,.68),label(k+.06,.68),label(k+.06,.84),label(k,.84)],'#d5edff')
        }
      }
    }
    svg+=solid(top,`url(#${id})`,'stroke="#ffffff88" stroke-width="2"')
    svg+=paint(ring(x,y,z,r*.86,n,angle),'none','stroke="#ffffffaa" stroke-width="3"')
    if(n===4){
      for(const p of ring(x,y,z,r*.48,n,angle))svg+=paint(ring(p.x,p.y,z,.009),'#124a99')
    }else if(n===8){
      svg+=paint(ring(x,y,z,.043,6,.4),'#086965')
      svg+=paint(ring(x,y,z,.034,6,.4),'#a4ffec')
    }else{
      svg+=paint(ring(x,y,z,.042),'#d86411')
      svg+=paint(ring(x,y,z,.037),'#fff2d3')
    }
    svg+=paint(ring(x,y,z,.017),'#163553')
    svg+=paint(ring(x,y,z,.006),'#fff')
  }

  function direction(u:number,v:number){
    return new Vector3(2*u/width-1,1-2*v/height,0).unproject(camera).sub(camera.position).normalize()
  }
  function projectPoint(world:XYZ):[number,number]{
    const p=new Vector3(...world).project(camera)
    return [(1+p.x)*width/2,(1-p.y)*height/2]
  }
  function pick(u:number,v:number):XYZ|null {
    const ray=new Ray(camera.position,direction(u,v))
    // The faces are in paint order, so the last covering face is visible.
    const hit=new Vector3()
    for(let i=faces.length-1;i>=0;i--){
      const face=faces[i]
      for(let j=2;j<face.length;j++){
        if(ray.intersectTriangle(face[0],face[j-1],face[j],false,hit))return hit.toArray()
      }
    }
    return null
  }
  return {image:'data:image/svg+xml;charset=utf-8,'+encodeURIComponent(svg+'</svg>'),pick,direction,projectPoint}
}

export function createDemo(){
  const cameras={head_left:makeView('head_left'),head_right:makeView('head_right'),
    wrist_left:makeView('wrist_left'),wrist_right:makeView('wrist_right')}
  const images={head_left:cameras.head_left.image,head_right:cameras.head_right.image,
    wrist_left:cameras.wrist_left.image,wrist_right:cameras.wrist_right.image}
  function point(camera:CameraId,u:number,v:number){
    if(!(u>=0&&u<width&&v>=0&&v<height))return null
    return cameras[camera].pick(u,v)
  }
  function ray(camera:CameraId,u:number,v:number){
    if(!point(camera,u,v))throw Error('请点击物品表面或工作台')
    return {origin:views[camera],direction:cameras[camera].direction(u,v).toArray()}
  }
  function project(camera:CameraId,world:XYZ){return cameras[camera].projectPoint(world)}
  function feature(seed?:CameraId|Pixel):{target:XYZ,marks:Pixel[]} {
    const source=typeof seed==='string'?seed:seed?.camera??'head_left'
    const ids=Object.keys(cameras) as CameraId[]
    if(!ids.includes(source))throw Error('请选择有效相机')
    // All practice cameras look at the bullseye on the cylinder.
    const click=typeof seed==='object'?seed:{u:width/2,v:height/2}
    const hit=point(source,click.u,click.v)
    if(!hit)throw Error('请点击物品表面或工作台')
    let target=hit, radius=width*.01
    for(const {x,y,z} of pieces){
      // Snap only on the marked face, never across a depth boundary.
      if(Math.abs(hit[2]-z)>1e-6)continue
      const [u,v]=project(source,[x,y,z])
      const distance=Math.hypot(u-click.u,v-click.v)
      if(distance<=radius){
        target=[x,y,z]
        radius=distance
      }
    }
    const marks:Pixel[]=[]
    for(const camera of [source,...ids.filter(id=>id!==source)]){
      const [u,v]=project(camera,target)
      const surface=point(camera,u,v)
      if(surface&&surface.every((value,i)=>Math.abs(value-target[i])<1e-6))marks.push({camera,u,v})
    }
    if(marks.length<2||marks[0].camera!==source)throw Error('请选择至少两个镜头可见的特征点')
    return {target,marks}
  }
  function refine([a,b]:Pixel[]){
    const hit=point(a.camera,a.u,a.v)
    if(!hit)throw Error('请点击物品表面或工作台')
    const [u,v]=project(b.camera,hit)
    const other=point(b.camera,u,v)
    if(!other||Math.hypot(u-b.u,v-b.v)>16||other.some((x,i)=>Math.abs(x-hit[i])>1e-6))
      throw Error('请在左右目中标记同一个细节')
    return [a,{camera:b.camera,u,v}]
  }
  return {images,width,height,point,ray,project,feature,refine}
}

// The practice depth is the visible surface of the synthetic scene. It
// demonstrates the depth convention, not the accuracy of stereo matching.
export function demoDepth(){
  const camera=makeView('head_left')
  const w=400,h=320,origin=views.head_left
  const z=new Float32Array(w*h), xyz=new Float32Array(3*w*h)
  const axis=camera.direction(width/2,height/2)
  for(let y=0;y<h;y++)for(let x=0;x<w;x++){
    const hit=camera.pick((x+.5)*width/w,(y+.5)*height/h)
    if(!hit)continue
    const i=y*w+x
    z[i]=(hit[0]-origin[0])*axis.x+(hit[1]-origin[1])*axis.y+(hit[2]-origin[2])*axis.z
    xyz.set(hit,3*i)
  }
  return {width:w,height:h,z,xyz,origin}
}
