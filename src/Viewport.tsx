import {useEffect, useLayoutEffect, useMemo, useRef, useState} from 'react'
import {ArrowUpDown,ArrowLeftRight,RotateCw,Box, Camera, CameraOff, LoaderCircle, Maximize, Minimize, Mouse, Plus, Minus, Scan, Orbit, Radio} from 'lucide-react'
import * as THREE from 'three'
import {OrbitControls} from 'three/addons/controls/OrbitControls.js'
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js'
import {createRobot} from './robot'
import {softwareRenderer} from './softwareRenderer'
import {interpolate, loadRobot, measuredPose, samePose, type LiveRobot, type Pose} from './urdf'
import {cameraNames, fmt, type Status,type Reading,type Snapshot,type XYZ} from './protocol'

function disposeMeshes(group:THREE.Object3D) {
  const materials=new Set<THREE.Material>()
  const geometries=new Set<THREE.BufferGeometry>()
  group.traverse(child=>{
    if(child instanceof THREE.Mesh||child instanceof THREE.LineSegments){
      geometries.add(child.geometry)
      for(const material of [child.material].flat()) materials.add(material)
    }
  })
  geometries.forEach(geometry=>geometry.dispose())
  materials.forEach(material=>material.dispose())
}

function sceneSetup(el: HTMLDivElement,onSoftware:()=>void,onFailure:()=>void) {
  const scene=new THREE.Scene()
  const cam=new THREE.OrthographicCamera(-1,1,1,-1,.01,40)
  let renderer:THREE.WebGLRenderer|ReturnType<typeof softwareRenderer>
  let env:THREE.WebGLRenderTarget|undefined
  function fallback(){
    const cpu=softwareRenderer(onFailure)
    onSoftware()
    return cpu
  }
  try{
    const gpu=new THREE.WebGLRenderer({antialias:true,alpha:true})
    gpu.setPixelRatio(Math.min(2,window.devicePixelRatio))
    gpu.shadowMap.enabled=true
    gpu.shadowMap.type=THREE.PCFShadowMap
    const room=new RoomEnvironment()
    const pmrem=new THREE.PMREMGenerator(gpu)
    env=pmrem.fromScene(room)
    scene.environment=env.texture
    scene.environmentIntensity=.4
    pmrem.dispose()
    room.dispose()
    renderer=gpu
  }catch{
    renderer=fallback()
  }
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
  const robot=createRobot()
  robot.position.y=.002
  scene.add(robot)
  let exact:LiveRobot|null=null
  let displayed:Pose|null=null, movingTo:Pose|null=null, animation=0, validUntil=0
  const ctrl=new OrbitControls(cam,renderer.domElement)
  ctrl.enablePan=false
  ctrl.minZoom=.65
  ctrl.maxZoom=2.6
  ctrl.maxPolarAngle=Math.PI/2-.02
  let project:((camera:THREE.Camera)=>void)|undefined, fit:(()=>void)|undefined
  const render=()=>{
    if(document.hidden||!el.clientWidth||!el.clientHeight)return
    if(renderer instanceof THREE.WebGLRenderer){
      renderer.render(scene,cam)
      project?.(cam)
    }else renderer.render(scene,cam,project)
  }
  // Project through the actual base_link including its floor offset. Screen
  // space strokes keep a constant width and stay visible through the model.
  function measure(reading:Reading|undefined, overlay:SVGSVGElement|null) {
    const measuring=!!project
    project=fit=undefined
    ctrl.minZoom=.65
    if(!reading||!overlay){
      if(measuring)home()
      return
    }
    const base=exact?.group.getObjectByName('base_link')
    const world=([x,y,z]:XYZ)=>base?base.localToWorld(new THREE.Vector3(x,y,z)):
      new THREE.Vector3(y,z+robot.position.y,x)
    const points=[reading.left,reading.right,reading.target].map(world)
    fit=()=>{
      cam.updateMatrixWorld()
      const bound=Math.max(1,...points.map(p=>{
        const {x,y}=p.clone().project(cam)
        return Math.max(Math.abs(x)/.78,Math.abs(y)/.75)
      }))
      if(bound>1){
        cam.zoom/=bound
        ctrl.minZoom=Math.min(.65,cam.zoom)
        cam.updateProjectionMatrix()
      }
    }
    const lines=overlay.querySelectorAll('line')
    const dots=overlay.querySelectorAll('circle')
    project=camera=>{
      const xy=points.map(p=>{
        const {x,y}=p.clone().project(camera)
        return [String((x+1)*el.clientWidth/2),String((1-y)*el.clientHeight/2)]
      })
      lines.forEach((line,i)=>{
        line.setAttribute('x1',xy[i][0]);line.setAttribute('y1',xy[i][1])
        line.setAttribute('x2',xy[2][0]);line.setAttribute('y2',xy[2][1])
      })
      dots.forEach((dot,i)=>{
        dot.setAttribute('cx',xy[i][0]);dot.setAttribute('cy',xy[i][1])
      })
    }
    // A higher vantage separates the target from the grippers in depth.
    // Frame once on entry and reset, never while orbiting or zooming.
    home()
  }
  function freeze(){
    cancelAnimationFrame(animation)
    movingTo=null
    return displayed!==null
  }
  function clearModel(){
    freeze()
    displayed=null
    if(!exact)return
    scene.remove(exact.group)
    disposeMeshes(exact.group)
    exact=null
    if(!(renderer instanceof THREE.WebGLRenderer))renderer.clearModel()
    robot.visible=true
    render()
  }
  function home(){
    if(project)cam.position.set(.8,5.3,5.95)
    else cam.position.set(3.2,2.35,5.95)
    cam.zoom=1
    cam.updateProjectionMatrix()
    ctrl.target.set(0, .84,0)
    ctrl.update()
    fit?.()
    render()
  }
  function resize() {
    const {clientWidth:w,clientHeight:h}=el
    if(!w||!h) return
    const half=Math.max(1.105,.78*h/w)
    Object.assign(cam,{left:-w/h*half,right:w/h*half,top:half,bottom:-half})
    cam.updateProjectionMatrix()
    renderer.setSize(w,h)
    fit?.()
    render()
  }
  ctrl.addEventListener('change',render)
  // Keep the loaded URDF, current camera and overlay if a GPU context
  // disappears after startup. Only the drawing surface changes.
  function loseContext(){
    try{
      const cpu=fallback()
      ctrl.disconnect()
      renderer.domElement.replaceWith(cpu.domElement)
      renderer.dispose()
      renderer=cpu
      ctrl.connect(renderer.domElement)
      resize()
    }catch{onFailure()}
  }
  if(env)renderer.domElement.addEventListener('webglcontextlost',loseContext,{once:true})
  document.addEventListener('visibilitychange',render)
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
    clearModel, freeze, measure,
    install(model:LiveRobot){
      exact=model
      exact.group.position.y=.002
      exact.group.visible=false
      scene.add(exact.group)
    },
    showCapture(joints:Snapshot['joints']) {
      if(!exact)return
      freeze()
      // Keep the last live pose separate. Do not blend across the time gap
      // or substitute the current finger opening for an unknown one.
      const model=exact
      const hidden:THREE.Object3D[]=[]
      for(const side of ['left','right'] as const){
        if(joints[side==='left'?'gripLeft':'gripRight']!=null)continue
        for(const n of [1,2]){
          const pivot=model.group.getObjectByName(side+'_gripper_finger_joint'+n)
          if(pivot?.visible){pivot.visible=false;hidden.push(pivot)}
        }
      }
      robot.visible=false
      model.group.visible=true
      model.update({...joints,gripLeft:joints.gripLeft??0,gripRight:joints.gripRight??0})
      render()
      return ()=>{
        if(exact!==model)return
        hidden.forEach(pivot=>{pivot.visible=true})
        robot.visible=!displayed
        model.group.visible=!!displayed
        if(displayed)model.update(displayed)
        render()
      }
    },
    update(target:Pose,expires:number) {
      if(!exact)return
      validUntil=expires
      if(movingTo&&samePose(movingTo,target))return
      cancelAnimationFrame(animation)
      const start=performance.now(), from=displayed
      const immediate=!movingTo||!from||!el.clientWidth
      movingTo=target
      if(from&&samePose(from,target))return
      robot.visible=false
      exact.group.visible=true
      // Blend only towards a measured position. On recovery snap straight to
      // the latest sample rather than replaying motion missed during a gap.
      let last=0
      function draw(){
        const now=performance.now()
        if(!exact||!movingTo)return
        if(now>=validUntil){freeze();return}
        const fraction=immediate ? 1 : (now-start)/100
        if(fraction>=1||now-last>=30){
          displayed=fraction>=1||!from?target:interpolate(from,target,fraction)
          exact.update(displayed)
          render()
          last=now
        }
        if(fraction<1) animation=requestAnimationFrame(draw)
      }
      if(immediate) draw()
      else animation=requestAnimationFrame(draw)
    },
    dispose(){
      freeze()
      ro.disconnect()
      ctrl.dispose()
      disposeMeshes(scene)
      sun.shadow.dispose()
      env?.dispose()
      renderer.domElement.removeEventListener('webglcontextlost',loseContext)
      document.removeEventListener('visibilitychange',render)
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

export function Viewport({status,online,visible,pending,report,onBusy,vision,reading,snapshot}:{
  vision:boolean,reading?:Reading,snapshot?:Snapshot,status:Status|null,online:boolean,
  pending:boolean,visible:boolean,report:(text:string)=>void,onBusy:(b:boolean)=>void
}){
  const [view,setView]=useState<'model'|'camera'>('model')
  const [wide,setWide]=useState(false)
  const overlay=useRef<SVGSVGElement>(null)
  useLayoutEffect(()=>setWide(false),[vision])
  const [failed,setFailed]=useState(false)
  const [software,setSoftware]=useState(false)
  const [model,setModel]=useState<'idle'|'loading'|'ready'|'error'>('idle')
  const [sync,setSync]=useState<'waiting'|'live'|'frozen'>('waiting')
  const [attempt,retry]=useState(0)
  const el=useRef<HTMLDivElement>(null)
  const studio=useRef<ReturnType<typeof sceneSetup>|null>(null)
  const connected=online&&!!status&&!status.data.dry_run
  // Loading belongs to the SSH session. A control-state change must never
  // retrigger a failed model download or hide a stop diagnosis.
  const canLoad=connected&&!failed
  const sample=useMemo(()=>connected?measuredPose(status,performance.now()):null,[connected,status])
  const active=connected&&model==='ready'
  const captured=active&&vision?snapshot?.joints:undefined
  const live=captured?null:sample

  // The scene and orbit camera live across tab/view switches. Neither a camera
  // switch nor a new status should start a second SDK download.
  useLayoutEffect(()=>{
    if(!el.current)return
    try { studio.current=sceneSetup(el.current,()=>setSoftware(true),()=>setFailed(true)) }
    catch { setFailed(true) }
    return ()=>{studio.current?.dispose();studio.current=null}
  },[])
  useLayoutEffect(()=>{
    const scene=studio.current
    if(!canLoad||!scene||status?.enabled)return
    const controller=new AbortController()
    const {signal}=controller
    setModel('loading')
    onBusy(true)
    function fail(){
      controller.abort()
      setModel('error')
      onBusy(false)
      report('实时模型加载失败，当前显示外观示意。请检查 SDK 和连接后重试。')
    }
    // The SSH model channel has its own 45 s limit. Do not change the status
    // watchdog or block the control UI forever if the IPC response is lost.
    const timer=window.setTimeout(fail,50000)
    async function load(){
      try {
        const data=await window.robot?.model()
        if(!data)throw Error('模型未返回')
        const result=await loadRobot(data,signal)
        signal.throwIfAborted()
        scene!.install(result)
        setModel('ready')
        onBusy(false)
      } catch {
        if(!signal.aborted)fail()
      } finally {clearTimeout(timer)}
    }
    void load()
    return ()=>{
      clearTimeout(timer)
      controller.abort()
      if(studio.current===scene)scene.clearModel()
      setModel('idle')
      setSync('waiting')
      onBusy(false)
    }
  },[canLoad,attempt,onBusy,report])
  useLayoutEffect(()=>{
    const scene=studio.current
    if(!active||!scene)return
    if(captured)return scene.showCapture(captured)
    const expire=()=>setSync(scene.freeze()?'frozen':'waiting')
    if(!live||live.expires<=performance.now()){expire();return}
    scene.update(live.pose,live.expires)
    setSync('live')
    const timer=window.setTimeout(expire,Math.max(0,live.expires-performance.now()))
    return ()=>clearTimeout(timer)
  },[live,active,captured])
  useEffect(()=>{
    const exit=(e:KeyboardEvent)=>{if(e.key==='Escape') setWide(false)}
    window.addEventListener('keydown',exit)
    return ()=>window.removeEventListener('keydown',exit)
  },[])
  const showPoint=vision && !!reading && !!(captured||status?.data.dry_run)
  useLayoutEffect(()=>{
    studio.current?.measure(showPoint?reading:undefined,overlay.current)
  },[reading,showPoint])
  const velocity=status?.data.feedback.chassis
  return <section className={'stage panel'+(wide?' expanded':'')}>
    <div className="stage-header">
      {vision?<h2><Box/>三维视图</h2>:<div className="view-switch">
        <button className={view==='model'?'chosen':''} onClick={()=>setView('model')}><Box/>三维视图</button>
        <button className={view==='camera'?'chosen':''} onClick={()=>setView('camera')}><Camera/>相机画面</button>
      </div>}
      <button aria-label={wide?'退出全屏':'放大视图'} className="icon-btn" onClick={()=>setWide(!wide)}>{wide?<Minimize/>:<Maximize/>}</button>
    </div>
    <div className="scene" hidden={!vision&&view!=='model'}>
      <div className="canvas" ref={el}/>
      {showPoint&&<svg className="measure-lines" role="img" aria-label="目标点与左右夹爪测距线" ref={overlay}>
        <line className="left"/><line className="right"/>
        <circle r={5} className="left"/><circle r={5} className="right"/><circle r={7}/>
      </svg>}
      <div className="scene-tag" role="status">
        {captured?<><span className="badge"><Camera/>拍摄时姿态</span>
          {(captured.gripLeft==null||captured.gripRight==null)&&<span className="badge amber">缺少开度的指爪已隐藏</span>}
        </>:<span className={'badge '+(active?(sync==='live'?'green':'amber'):'')}>
          {model==='loading'?<LoaderCircle className="spin"/>:active?<Radio/>:<Orbit/>}
          {model==='loading'?'正在加载实时模型':!active?'外观示意':sync==='live'?'关节同步':
            sync==='frozen'?'姿态已冻结':'外观示意 · 等待关节反馈'}
        </span>}
        {software&&!failed&&<span className="badge" title="WebGL 不可用，使用本机 CPU 绘制三维模型">软件渲染</span>}
        {connected&&model==='error'&&<button disabled={status.enabled||pending||status.data.state.mode!=='disarmed'} onClick={()=>retry(i=>i+1)}>重试加载模型</button>}
      </div>
      {failed&&<div className="camera-empty">无法显示 3D，图形和软件渲染均不可用</div>}
      <div className="viewport-tools">
        <button aria-label="放大" onClick={()=>studio.current?.zoom(1.15)}><Plus/></button>
        <button aria-label="缩小" onClick={()=>studio.current?.zoom(1/1.15)}><Minus/></button>
        <button aria-label="重置视角" onClick={()=>studio.current?.home()}><Scan/></button>
      </div>
      <div className="scene-help"><Mouse size={14}/> 拖动旋转 · 滚轮缩放</div>
    </div>
    {!vision&&view==='camera'&&<CameraView online={connected&&visible}/>}
    {!vision&&<div className="velocities">{['纵向速度','横向速度','角速度'].map((name,i)=>
      <div key={name}><div>{i===0?<ArrowUpDown size={14}/>:i===1?<ArrowLeftRight size={14}/>:<RotateCw size={14}/>}{name}</div><strong>{fmt(velocity&&[velocity.vx,velocity.vy,velocity.wz][i],2)}</strong> <small>{i===2?'rad/s':'m/s'}</small></div>)}</div>}
  </section>
}
