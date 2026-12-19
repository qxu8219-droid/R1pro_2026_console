import {Matrix3,Vector3} from 'three'
import type {CameraId,XYZ} from './protocol'

export type Pixel={camera:CameraId,u:number,v:number}
type Geometry={
  ray:(camera:CameraId,u:number,v:number)=>{origin:XYZ,direction:XYZ}
  project:(camera:CameraId,world:XYZ)=>[number,number]
}

// Minimise the sum of the squared perpendicular distances to the selected rays.
// For unit direction d, I - d dᵀ projects a vector onto the normal plane.
export function triangulate(geometry:Geometry, clicks:Pixel[]):XYZ {
  if(clicks.length<2 || clicks.length>4 || new Set(clicks.map(p=>p.camera)).size!==clicks.length)
    throw Error('请在不同画面中标记同一个特征点')
  const normal=new Matrix3().multiplyScalar(0)
  const rhs=new Vector3()
  const rays=clicks.map(({camera,u,v})=>{
    const ray=geometry.ray(camera,u,v)
    const origin=new Vector3(...ray.origin)
    const d=new Vector3(...ray.direction).normalize()
    const {x,y,z}=d
    const P=new Matrix3().set(1-x*x,-x*y,-x*z,-y*x,1-y*y,-y*z,-z*x,-z*y,1-z*z)
    P.elements.forEach((val,i)=>normal.elements[i]+=val)
    rhs.add(origin.clone().applyMatrix3(P))
    return {camera,u,v,d,origin}
  })
  const parallax=rays.some(a=>rays.some(b=>a.origin.distanceTo(b.origin)>.02 && a.d.clone().cross(b.d).length()>.015))
  if(!parallax || normal.determinant()<1e-8)throw Error('视差太小，请再选一个视角')
  const point=rhs.applyMatrix3(normal.invert())
  const target=point.toArray()
  for(const {camera,u,v,d,origin} of rays){
    const offset=point.clone().sub(origin)
    const range=offset.dot(d)
    if(!Number.isFinite(range)||range<(camera.startsWith('head')?.18:.07)||range>3)
      throw Error('交点超出范围，请核对选点')
    const [x,y]=geometry.project(camera,target)
    if(offset.cross(d).length()>.015 || Math.hypot(x-u,y-v)>5)
      throw Error('各视角的标记不一致，请放大画面，点选同一处细节')
  }
  return target
}

export type PointQuery={mode:'auto',seed?:CameraId|Pixel}|{mode:'manual'|'refine',clicks:Pixel[]}
export type PointMatch={target:XYZ,marks:Pixel[]}

// The marker positions and XYZ always belong to the same measurement.
export function locate(geometry:Geometry & {feature:(seed?:CameraId|Pixel)=>PointMatch},
    query:PointQuery, refine?:(clicks:Pixel[])=>Pixel[]):PointMatch {
  if(query.mode==='auto')return geometry.feature(query.seed)
  if(query.mode==='manual')return {target:triangulate(geometry,query.clicks),marks:query.clicks}
  if(!refine)throw Error('双目精修尚未就绪')
  const marks=refine(query.clicks)
  const target=triangulate(geometry,marks)
  for(const p of marks){
    const [x,y]=geometry.project(p.camera,target)
    if(Math.hypot(p.u-x,p.v-y)>1.5)throw Error('精修后仍有偏差，请放大检查左右目选点')
  }
  return {target,marks}
}
