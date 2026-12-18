import {useEffect, useLayoutEffect, useMemo, useRef, useState, type MouseEvent} from 'react'
import {CameraOff,Crosshair,Focus,Grid2X2,LoaderCircle,Maximize2,RefreshCw,ScanLine,X} from 'lucide-react'
import {cameraNames,fresh,motionBusy,type CameraId,type Reading,type Snapshot,type Status,type XYZ} from './protocol'
import {measuredPose} from './urdf'
import {createDemo} from './measurementDemo'
import './vision.css'

const cameras=Object.keys(cameraNames) as CameraId[]
type Pixel = {camera:CameraId,u:number,v:number}
type Capture = {frame?:Snapshot, candidate?:{shot:Snapshot,arrived:number}, error?:string, loading?:boolean}
const stale = '关节或底盘反馈已过期'
type Selection = {pixel?:Pixel, reading?:Reading, error?:string, matching?:boolean}

function practiceFrame(s:Status, demo:ReturnType<typeof createDemo>):Snapshot {
  const f=s.data.feedback
  const sizes=Object.fromEntries(cameras.map(name=>[name,[demo.width,demo.height]])) as Snapshot['sizes']
  return {id:'demo',images:demo.images,sizes,
    joints:{left:f.arm_left.pos,right:f.arm_right.pos,torso:s.torso!},
    left:f.ee_left.pos as XYZ,right:f.ee_right.pos as XYZ}
}

// These checks only affect the display of a measurement. They never issue or gate commands.
function useBlocked(s:Status|null,pending:boolean,received:number) {
  const [expired,setExpired]=useState<number>()
  // A new UI state (e.g. a just-decoded image) cannot extend the lifetime
  // of a robot sample received earlier, even before this page was opened.
  const deadline=useMemo(()=>{
    if(!s||s.data.dry_run)return Infinity
    const pose=measuredPose(s,received)
    if(!pose||!fresh(s,'chassis'))return 0
    return Math.min(pose.expires,received+350-1000*s.data.ros.feedback_age_s.chassis!)
  },[s,received])
  useLayoutEffect(()=>{
    if(!deadline||!Number.isFinite(deadline))return
    const timer=window.setTimeout(()=>setExpired(deadline),Math.max(0,deadline-performance.now()))
    return ()=>clearTimeout(timer)
  },[deadline])
  if(!s)return '连接机器人或进入模拟练习后即可测量'
  if(pending||s.enabled||s.data.state.mode!=='disarmed'||motionBusy(s))
    return '切页不会停止运动，请手动停控并确认停稳后再测量'
  if(s.data.dry_run)return ''
  if(expired===deadline||deadline<=performance.now())return stale
  const {vx,vy,wz}=s.data.feedback.chassis
  return [vx,vy,wz].every(x=>Math.abs(x)<.01)?'':'请保持底盘静止'
}

// A preview has neither a measurement ID nor a synchronized joint pose.
// A missing camera should not hide the other three.
function usePreview(active:boolean) {
  const [images,update]=useState<Partial<Record<CameraId,string>>>({})
  useEffect(()=>{
    if(!active){update({});return}
    let closed=false, timer=0
    async function poll(){
      const images=await window.robot?.cameraGrid(document.visibilityState==='visible').catch(()=>null)
      if(closed)return
      update(images||{})
      timer=window.setTimeout(poll,350)
    }
    void poll()
    return ()=>{
      closed=true
      clearTimeout(timer)
      void window.robot?.cameraGrid(false).catch(()=>{})
    }
  },[active])
  return images
}

function moved(s:Status,frame:Snapshot) {
  return (['left','right','torso'] as const).some(side=>{
    const live=side==='torso'?s.torso:s.data.feedback[`arm_${side}`].pos
    return !live || frame.joints[side].some((q,i)=>Math.abs(q-live[i])>=.005)
  })
}

type Props = {status:Status|null, received:number, pending:boolean, loadingModel:boolean, simulate?:()=>void,
  onReading:(reading:Reading|undefined)=>void}

export function Vision({status:s,received,pending,loadingModel,simulate,onReading}:Props){
  const demo=useMemo(()=>s?.data.dry_run?createDemo():null,[s?.data.dry_run])
  const [zoom,setZoom]=useState<CameraId|null>(null)
  const [capture,setCapture]=useState<Capture>({})
  const [selection,select]=useState<Selection>({})
  const {frame,loading,candidate}=capture
  const {pixel,reading,matching}=selection
  const unavailable=useBlocked(s,pending,received)
  const previewing=!!s && !demo && !pending && !s.enabled && s.data.state.mode==='disarmed' &&
    !loadingModel && !frame && !loading && !!(capture.error||unavailable)
  const preview=usePreview(previewing)
  const cancel=useRef<(()=>void)|null>(null)
  const started=useRef(false)

  function invalidate(error:string){
    cancel.current?.()
    setCapture({error})
    select({})
  }
  function acquire(){
    if(!s||unavailable||loadingModel)return
    started.current=true
    cancel.current?.()
    select({})
    if(demo){
      setCapture({frame:practiceFrame(s,demo)})
      return
    }
    const id=crypto.randomUUID()
    setCapture({loading:true})
    let timer=window.setTimeout(()=>invalidate('采集超时，请重新采集'),20000)
    const release=()=>{
      clearTimeout(timer)
      window.robot?.releaseSnapshot(id)
      cancel.current=null
    }
    cancel.current=release
    async function load(){
      const result=await window.robot?.snapshot(id)
      if(cancel.current!==release)return
      if(!result||'error' in result)return invalidate(result?.error||'无法采集四路快照')
      if(result.id!==id)return invalidate('快照编号不一致，请重新采集')
      clearTimeout(timer)
      timer=window.setTimeout(()=>invalidate('快照已过期，请重新采集'),120000)
      setCapture({candidate:{shot:result,arrived:performance.now()},loading:true})
    }
    load().catch(()=>{if(cancel.current===release)invalidate('无法采集四路快照，请重新采集')})
  }

  useEffect(()=>{
    if(!started.current && !unavailable && !loadingModel)acquire()
  },[unavailable,loadingModel])
  useLayoutEffect(()=>()=>{cancel.current?.();onReading(undefined)},[onReading])
  useLayoutEffect(()=>{onReading(reading)},[reading,onReading])
  useLayoutEffect(()=>{
    if(!candidate)return
    const timer=window.setTimeout(()=>invalidate(stale+'，请重新采集'),2000)
    return ()=>clearTimeout(timer)
  },[candidate])
  useLayoutEffect(()=>{
    if(!frame&&!loading)return
    // A transient gap during decoding/transfer must not cancel the SSH
    // request. Never expose the returned frame until feedback is fresh.
    if(loading&&unavailable===stale)return
    if(!s||unavailable)return invalidate((unavailable||'连接已断开')+'，请重新采集')
    if(demo)return
    // Confirm using a status received after the last image packet, never
    // the last status before a long download.
    if(candidate&&received<=candidate.arrived)return
    const shot=frame??candidate?.shot
    if(shot&&moved(s,shot))return invalidate('机器人姿态已变化，请重新采集')
    if(candidate)setCapture({frame:candidate.shot})
  },[s,unavailable,frame,loading,demo,candidate,received])

  async function pick(pixel:Pixel){
    if(!frame||unavailable||matching)return
    const {camera,u,v}=pixel
    const pending={pixel,matching:true}
    select(pending)
    // Ignore replies arriving after another capture, a clear, or a pose change.
    function finish(next:Selection){select(current=>current===pending?next:current)}
    try {
      const target=demo?.point(camera,u,v)
      const reply=demo?(target?{target}:{error:'请点击物品表面或工作台'}):await window.robot?.measure(frame.id,camera,u,v)
      if(!reply||'error' in reply)return finish({error:reply?.error||'无法定位选点'})
      finish({pixel,reading:{target:reply.target,left:frame.left,right:frame.right}})
    } catch {finish({error:'测量未完成，请重新采集'})}
  }
  const controlling=pending||s?.enabled
  const badge=pending?'申请控制中':s?.enabled?'已使能':demo?'模拟场景':frame?'同步快照':previewing?'仅预览 · 不可测量':!s?'未连接':'只读'
  const error=controlling?unavailable:capture.error||unavailable||selection.error
  const tip=loadingModel?'正在加载模型…':candidate?'正在核对拍摄姿态…':loading?'采集四路快照中，请保持机器人与场景静止':matching?
    '正在匹配其他视角…':reading?'点击其他特征点可重新测量，物品移动后请重新采集':'点击任意画面中至少两个镜头可见的清晰特征点'
  return <>
    <section className="panel vision-work">
      <div className="vision-tools">
        <h2><Crosshair/>单点测距</h2>
        <span className={'badge'+(controlling||previewing?' amber':frame?' green':'')}>{badge}</span>
        <div className="push"/>
        {simulate?<button className="btn primary" onClick={simulate}>模拟练习</button>:<>
          <button className="btn" disabled={!pixel&&!selection.error} onClick={()=>select({})}><X/>清除选点</button>
          <button className="btn primary" disabled={!!unavailable||loading||loadingModel} onClick={acquire}>
            <RefreshCw className={loading?'spin':''}/>重新采集</button>
        </>}
      </div>
      <div className={'vision-grid'+(zoom?' single':'')}>
        {cameras.map(camera=><CameraTile key={camera} frame={frame} preview={previewing?preview[camera]:undefined} camera={camera} zoom={zoom} setZoom={setZoom}
          pixel={pixel} loading={loading} pick={pick} failed={()=>invalidate('快照尺寸不匹配或无法解码，请重新采集')}/>)}
      </div>
      <div className={'vision-hint'+(error?' warn':'')} role="status">
        {loading||matching?<LoaderCircle className="spin"/>:<Focus/>}{error||tip}
      </div>
    </section>
    <Results reading={reading} camera={pixel?.camera}/>
  </>
}

function CameraTile({frame,preview,camera,zoom,setZoom,pixel,loading,pick,failed}:{
  frame?:Snapshot,preview?:string,camera:CameraId,zoom:CameraId|null,setZoom:(id:CameraId|null)=>void,
  pixel?:Pixel,loading?:boolean,pick:(p:Pixel)=>void,failed:()=>void
}){
  const [width,height]=frame?.sizes[camera]??[1,1]
  const active=pixel?.camera===camera
  const label=cameraNames[camera]
  function click(e:MouseEvent<HTMLImageElement>){
    const image=e.currentTarget
    if(!image.complete||image.naturalWidth!==width||image.naturalHeight!==height)return
    const rect=image.getBoundingClientRect()
    const scale=Math.min(rect.width/width,rect.height/height)
    const u=(e.clientX-rect.left-rect.width/2)/scale+width/2
    const v=(e.clientY-rect.top-rect.height/2)/scale+height/2
    if(u>=0&&u<width&&v>=0&&v<height)pick({camera,u,v})
  }
  return <div className={'vision-tile'+(active?' selected':'')} hidden={!!zoom&&zoom!==camera}>
    {frame?<img key={frame.id} src={frame.images[camera]} alt={label+'测量快照'} draggable={false} onClick={click}
      onError={failed} onLoad={({currentTarget:img})=>{
        if(img.naturalWidth!==width||img.naturalHeight!==height)failed()
      }}/>:preview?<img className="vision-preview" src={preview} alt={label+'预览'} draggable={false}/>:loading?<LoaderCircle className="spin"/>:<CameraOff/>}
    {active&&<svg className="point-marker" viewBox={`0 0 ${width} ${height}`} aria-hidden="true">
      <g transform={`translate(${pixel.u} ${pixel.v}) scale(${width/(zoom?900:460)})`} stroke="white" strokeWidth="2" fill="none">
        <circle r="10"/><path d="M-17 0H-5M5 0H17M0-17V-5M0 5V17"/><circle r="3" fill="#ff9e25" stroke="none"/>
      </g>
    </svg>}
    <span>{label}</span>
    <button aria-label={zoom?'恢复四宫格':'放大'+label} disabled={!frame&&!preview&&!zoom} onClick={()=>setZoom(zoom?null:camera)}>
      {zoom?<Grid2X2/>:<Maximize2/>}
    </button>
  </div>
}

function Results({reading,camera}:{reading?:Reading,camera?:CameraId}){
  const axes=['X','Y','Z']
  return <section className="panel point-results" aria-label="测量结果">
    <h2><ScanLine/>测量结果<small className="push">{camera?cameraNames[camera]+' · ':''}mm</small></h2>
    <h3>目标三维坐标 <small>base_link</small></h3>
    <div className="point-coordinates">
      {axes.map((axis,i)=><div key={axis}><span>{axis}</span><strong>{reading?Math.round(reading.target[i]*1000):'—'}</strong></div>)}
    </div>
    <h3>距夹爪原点 <small>直线距离</small></h3>
    {(['left','right'] as const).map(side=>{
      const delta=reading?.target.map((v,i)=>(v-reading[side][i])*1000)
      return <div className={'point-distance '+side} key={side}>
        <b><i/>{side==='left'?'左':'右'}夹爪</b>
        <strong>{delta?Math.round(Math.hypot(...delta)):'—'}</strong>
        <div>{axes.map((name,i)=>{
          const d=delta?Math.round(delta[i]):null
          return <span key={name}>Δ{name} {d===null?'—':(d>0?'+':'')+d}</span>
        })}</div>
      </div>
    })}
    <p>偏差 = 目标 − 夹爪原点　·　X 前　Y 左　Z 上</p>
  </section>
}
