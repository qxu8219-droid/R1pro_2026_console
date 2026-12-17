import {useEffect, useRef, useState} from 'react'
import {ArrowUpDown,ArrowLeftRight,RotateCw,Box, Camera, CameraOff, LoaderCircle, Maximize, Minimize, Mouse, Plus, Minus, Scan, Orbit, Radio} from 'lucide-react'
import * as THREE from 'three'
import {OrbitControls} from 'three/addons/controls/OrbitControls.js'
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js'
import {createRobot} from './robot'
import {loadRobot} from './urdf'
import {cameraNames, fmt, fresh, type Status, type ModelData} from './protocol'

function sceneSetup(el: HTMLDivElement, data:ModelData|null) {
  const scene=new THREE.Scene()
  const cam=new THREE.OrthographicCamera(-1,1,1,-1,.01,40)
  const renderer=new THREE.WebGLRenderer({antialias:true,alpha:true})
  renderer.setPixelRatio(Math.min(2,window.devicePixelRatio))
  renderer.shadowMap.enabled=true
  renderer.shadowMap.type=THREE.PCFShadowMap
  const room=new RoomEnvironment()
  const pmrem=new THREE.PMREMGenerator(renderer)
  const env=pmrem.fromScene(room)
  scene.environment=env.texture
  scene.environmentIntensity=.4
  pmrem.dispose()
  room.dispose()
  const hemi=new THREE.HemisphereLight(0xf4f8ff,0x9caeba,1.55)
  const sun=new THREE.DirectionalLight(0xfffaf4,2.1)
  sun.position.set(-3,5,4)
  sun.castShadow=true
  Object.assign(sun.shadow.camera,{left:-1.6,right:1.6,top:2,bottom:-1.5,near:.1,far:14})
  sun.shadow.mapSize.set(1024,1024)
  sun.shadow.normalBias=.002
  sun.shadow.radius=5
  const rim=new THREE.DirectionalLight(0xd9e8ff,1.45)
  rim.position.set(3,2,-3)
  scene.add(hemi,sun,rim)
  const plane=new THREE.Mesh(new THREE.PlaneGeometry(10,10),new THREE.ShadowMaterial({opacity:.14,color:0x213659}))
  plane.rotation.x=-Math.PI/2
  plane.position.y=-.002
  plane.receiveShadow=true
  scene.add(plane)
  const grid=new THREE.GridHelper(10,50,0xa4b2c5,0xa4b2c5)
  grid.material.transparent=true
  grid.material.opacity=.39
  grid.position.y=-.003
  scene.add(grid)
  scene.fog=new THREE.Fog(0xf3f6fa,6.45,8.55)
  for(const [radius,opacity] of [[.43,.45],[.48,.19]]) {
    const ring=new THREE.Mesh(new THREE.RingGeometry(radius-.003,radius,96), new THREE.MeshBasicMaterial({color:0x3974f5,transparent:true,opacity}))
    ring.rotation.x=-Math.PI/2; scene.add(ring)
  }
  const exact=data ? loadRobot(data) : null
  const robot=exact?.group ?? createRobot()
  robot.position.y=.002
  scene.add(robot)
  const ctrl=new OrbitControls(cam,renderer.domElement)
  ctrl.enablePan=false
  ctrl.minZoom=.65
  ctrl.maxZoom=2.6
  ctrl.maxPolarAngle=Math.PI/2-.02
  const render=()=>renderer.render(scene,cam)
  function home(){
    cam.position.set(3.2,2.35,5.95)
    cam.zoom=1
    cam.updateProjectionMatrix()
    ctrl.target.set(0, .84,0)
    ctrl.update()
    render()
  }
  function resize() {
    const {clientWidth:w,clientHeight:h}=el
    if(!w||!h) return
    const half=Math.max(1.105,.78*h/w)
    Object.assign(cam,{left:-w/h*half,right:w/h*half,top:half,bottom:-half})
    cam.updateProjectionMatrix()
    renderer.setSize(w,h)
    render()
  }
  ctrl.addEventListener('change',render)
  el.append(renderer.domElement)
  const ro=new ResizeObserver(resize)
  ro.observe(el)
  home();resize()
  return {
    home,
    zoom(delta:number){
      cam.zoom=THREE.MathUtils.clamp(cam.zoom*delta,ctrl.minZoom,ctrl.maxZoom)
      cam.updateProjectionMatrix()
      render()
    },
    update(s:Status) {
      if(!exact||!s.torso)return
      const f=s.data.feedback
      exact.update({left:f.arm_left.pos,right:f.arm_right.pos,torso:s.torso,gripLeft:f.gripper_left.pos,gripRight:f.gripper_right.pos})
      render()
    },
    dispose(){
      ro.disconnect()
      ctrl.dispose()
      scene.traverse(child=>{
        if(child instanceof THREE.Mesh||child instanceof THREE.LineSegments){
          child.geometry.dispose()
          for(const material of [child.material].flat())material.dispose()
        }
      })
      sun.shadow.dispose()
      env.dispose()
      renderer.dispose()
      renderer.domElement.remove()
    }
  }
}

function CameraView({online}:{online:boolean}){
  const [camera,setCamera]=useState<keyof typeof cameraNames>('head_left')
  const [image,setImage]=useState<string|null>(null)
  const [loading,setLoading]=useState(true)
  useEffect(()=>{
    let cancel=false,timer=0
    setImage(null);setLoading(true)
    async function next(){
      let jpeg=null
      if(document.visibilityState==='visible') jpeg=await window.robot?.camera(camera).catch(()=>null)
      if(cancel) return
      setImage(jpeg || null)
      setLoading(false)
      timer=window.setTimeout(next,jpeg?160:650)
    }
    if(online)void next()
    return ()=>{cancel=true;clearTimeout(timer);if(online)void window.robot?.camera('')}
  },[camera,online])
  return <div className="cameras">
    {image&&online ? <img src={image} alt={cameraNames[camera]}/> :
      <div className="camera-empty"><CameraOff size={38}/>{!online?'连接真机后可查看实时画面':loading?'正在获取画面…':'暂未收到画面，正在重试'}</div>}
    <div className="camera-options">{(Object.keys(cameraNames) as (keyof typeof cameraNames)[]).map(k=>
      <button key={k} className={k===camera?'selected':''} onClick={()=>setCamera(k)}>{cameraNames[k]}</button>)}</div>
  </div>
}

export function Viewport({status,online,visible,report,onBusy}:{status:Status|null,online:boolean,visible:boolean,report:(text:string)=>void,onBusy:(b:boolean)=>void}){
  const [view,setView]=useState<'model'|'camera'>('model')
  const [wide,setWide]=useState(false)
  const [failed,setFailed]=useState(false)
  const [loading,setLoading]=useState(false)
  const [model,setModel]=useState<ModelData|null>(null)
  const [showModel,setShowModel]=useState(false)
  const el=useRef<HTMLDivElement>(null)
  const studio=useRef<ReturnType<typeof sceneSetup>|null>(null)
  const current=useRef(0)
  const synced=online&&status?.torso&&['arm_left','arm_right','gripper_left','gripper_right'].every(k=>fresh(status,k))
  const active=showModel&&online?model:null
  useEffect(()=>{
    if(!online){ current.current++; setModel(null);setShowModel(false);setLoading(false);onBusy(false) }
  },[online,onBusy])
  useEffect(()=>{
    if(!el.current||view!=='model')return
    try {
      studio.current=sceneSetup(el.current,active)
      setFailed(false)
    } catch {
      if(active){setShowModel(false);setModel(null);report('无法解析机器人模型，已恢复外观示意')}
      else setFailed(true)
    }
    return ()=>{studio.current?.dispose();studio.current=null}
  },[active,view,report])
  useEffect(()=>{if(visible&&active&&status&&synced) studio.current?.update(status)},[status,active,view,synced,visible])
  useEffect(()=>{
    const exit=(e:KeyboardEvent)=>{if(e.key==='Escape') setWide(false)}
    window.addEventListener('keydown',exit)
    return ()=>window.removeEventListener('keydown',exit)
  },[])
  async function toggleModel(){
    if(model){setShowModel(!showModel);return}
    const id=++current.current
    setLoading(true);onBusy(true)
    try {
      const result=await window.robot?.model()
      if(id!==current.current)return
      if(!result)throw Error()
      setModel(result);setShowModel(true)
    } catch { if(id===current.current)report('读取模型失败，请检查 SDK 的 r1pro_2026.urdf 与网格文件') }
    finally {if(id===current.current){setLoading(false);onBusy(false)}}
  }
  const velocity=fresh(status,'chassis')?status?.data.feedback.chassis:null
  return <section className={'stage panel'+(wide?' expanded':'')}>
    <div className="stage-header">
      <div className="view-switch">
        <button className={view==='model'?'chosen':''} onClick={()=>setView('model')}><Box/>三维视图</button>
        <button className={view==='camera'?'chosen':''} onClick={()=>setView('camera')}><Camera/>相机画面</button>
      </div>
      <button aria-label={wide?'退出全屏':'放大视图'} className="icon-btn" onClick={()=>setWide(!wide)}>{wide?<Minimize/>:<Maximize/>}</button>
    </div>
    {view==='model'? <div className="scene">
      <div className="canvas" ref={el}/>
      <div className="scene-tag"><span className={'badge '+(active?(synced?'green':'amber'):'')}><Orbit/>{active?(synced?'关节同步':'姿态已冻结'):'外观示意'}</span>
        {online&&<button disabled={loading||status?.enabled} onClick={toggleModel}>{loading?<LoaderCircle className="spin"/>:<Radio/>}{loading?'读取模型…':active?'返回示意':'加载实时模型'}</button>}</div>
      {failed&&<div className="camera-empty">无法显示 3D，请检查 WebGL 支持</div>}
      <div className="viewport-tools">
        <button aria-label="放大" onClick={()=>studio.current?.zoom(1.15)}><Plus/></button>
        <button aria-label="缩小" onClick={()=>studio.current?.zoom(1/1.15)}><Minus/></button>
        <button aria-label="重置视角" onClick={()=>studio.current?.home()}><Scan/></button>
      </div>
      <div className="scene-help"><Mouse size={14}/> 拖动旋转 · 滚轮缩放</div>
    </div>:<CameraView online={online&&visible}/>}
    <div className="velocities">{['纵向速度','横向速度','角速度'].map((name,i)=>
      <div key={name}><div>{i===0?<ArrowUpDown size={14}/>:i===1?<ArrowLeftRight size={14}/>:<RotateCw size={14}/>}{name}</div><strong>{fmt(velocity&&[velocity.vx,velocity.vy,velocity.wz][i],2)}</strong> <small>{i===2?'rad/s':'m/s'}</small></div>)}</div>
  </section>
}
