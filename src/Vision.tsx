import {useEffect, useLayoutEffect, useMemo, useRef, useState, type MouseEvent} from 'react'
import {CameraOff,Crosshair,Focus,Grid2X2,LoaderCircle,Maximize2,RefreshCw,ScanLine,ScanSearch,X} from 'lucide-react'
import {cameraNames,fresh,motionBusy,type CameraId,type Reading,type Snapshot,type Status,type XYZ} from './protocol'
import {createDemo} from './measurementDemo'
import {LocalMeasurement} from './localMeasurement'
import {locate,type Pixel,type PointQuery} from './triangulate'
import './vision.css'

const cameras=Object.keys(cameraNames) as CameraId[]
type Selection = {marks:Pixel[], reading?:Reading, error?:string, matching?:boolean,
  automatic?:boolean, snapped?:boolean}

function practiceFrame(s:Status, demo:ReturnType<typeof createDemo>):Snapshot {
  const f=s.data.feedback
  const sizes=Object.fromEntries(cameras.map(name=>[name,[demo.width,demo.height]])) as Snapshot['sizes']
  return {id:'demo',images:demo.images,sizes,lenses:null,capturedAt:Date.now(),skewMs:0,
    joints:{left:f.arm_left.pos,right:f.arm_right.pos,torso:s.torso!,
      gripLeft:f.gripper_left.pos,gripRight:f.gripper_right.pos},
    left:f.ee_left.pos as XYZ,right:f.ee_right.pos as XYZ}
}

// These checks only affect the display of a measurement. They never issue or gate commands.
function useCaptureBlock(s:Status|null,pending:boolean,received:number) {
  const [expired,setExpired]=useState<number>()
  // A new UI state (e.g. a just-decoded image) cannot extend the lifetime
  // of a robot sample received earlier, even before this page was opened.
  const deadline=useMemo(()=>{
    if(!s||s.data.dry_run)return Infinity
    // The jaw opening affects the finger meshes only. Arm and torso
    // feedback determine the camera poses and gripper link origins.
    const keys=['arm_left','arm_right','chassis']
    const ages=s.data.ros.feedback_age_s
    if(!s.data.ros.online||!keys.every(k=>fresh(s,k))||
       !s.torso||s.torso.length!==4||!s.torso.every(Number.isFinite)||
       ages.torso==null||!Number.isFinite(ages.torso)||ages.torso<0)return 0
    return received+350-1000*Math.max(ages.torso,...keys.map(k=>ages[k]!))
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
  if(expired===deadline||deadline<=performance.now())return '等待关节与底盘反馈'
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

type Props = {status:Status|null, received:number, pending:boolean, loadingModel:boolean, simulate?:()=>void,
  visible:boolean, frame?:Snapshot, setFrame:(frame:Snapshot|undefined)=>void,
  onReading:(reading:Reading|undefined)=>void}

export function Vision({status:s,received,pending,loadingModel,simulate,onReading,visible,frame,setFrame}:Props){
  const demo=useMemo(()=>s?.data.dry_run?createDemo():null,[s?.data.dry_run])
  const [zoom,setZoom]=useState<CameraId|null>(null)
  const [loading,setLoading]=useState(false)
  const [failure,setFailure]=useState('')
  const [manual,setManual]=useState(false)
  const [selection,select]=useState<Selection>({marks:[]})
  const {marks,reading,matching}=selection
  const blocked=useCaptureBlock(s,pending,received)
  const controlling=!!(pending||s?.enabled||(s&&s.data.state.mode!=='disarmed')||motionBusy(s))
  const previewing=visible && !!s && !demo && !controlling && !loadingModel && !frame && !loading && !!(failure||blocked)
  const preview=usePreview(previewing)
  const cancel=useRef<(()=>void)|null>(null)
  const local=useRef<LocalMeasurement|null>(null)
  const started=useRef(false)

  function clear(){
    select({marks:[]})
    setFailure('')
  }
  function acquire(){
    if(!s||blocked||loadingModel||loading||!visible)return
    started.current=true
    setFailure('')
    if(demo){
      clear()
      setFrame(practiceFrame(s,demo))
      return
    }
    const id=crypto.randomUUID()
    setLoading(true)
    let next:LocalMeasurement|undefined
    const timer=window.setTimeout(()=>finish('采集超时，请重试'),25000)
    function finish(error?:string){
      if(cancel.current!==finish)return
      clearTimeout(timer)
      cancel.current=null
      next?.dispose()
      window.robot?.releaseSnapshot(id)
      setLoading(false)
      if(error)setFailure(error)
    }
    cancel.current=finish
    async function load(){
      const result=await window.robot?.snapshot(id)
      if(cancel.current!==finish)return
      if(!result||'error' in result)return finish(result?.error||'无法采集四路快照')
      if(result.id!==id)return finish('快照编号不一致，请重新采集')
      next=new LocalMeasurement()
      await next.load(result)
      if(cancel.current!==finish)return
      // Swap only after all four images and their geometry decode successfully.
      // A failed refresh must not discard a user's existing measurements.
      local.current?.dispose()
      local.current=next
      next=undefined
      clear()
      setFrame(result)
      finish()
    }
    load().catch(()=>finish('四路画面或标定无法载入，请检查后重试'))
  }

  useEffect(()=>{
    if(visible&&!frame&&!started.current&&!blocked&&!loadingModel)acquire()
  },[visible,frame,blocked,loadingModel])
  useLayoutEffect(()=>()=>{
    cancel.current?.()
    local.current?.dispose()
    onReading(undefined)
  },[onReading])
  useLayoutEffect(()=>{onReading(reading)},[reading,onReading])
  useLayoutEffect(()=>{
    if(!visible||controlling||!s){
      cancel.current?.()
      started.current=false
    }
    if(controlling||!s){
      local.current?.dispose()
      local.current=null
      setFrame(undefined)
      clear()
    }
  },[visible,controlling,!!s,setFrame])

  // Corrections replace a mark in place: the first selected camera stays
  // the reference even if a later manual correspondence was incorrect.
  const anchor=manual?marks[0]:undefined
  function pick(pixel:Pixel){
    if(!frame||controlling||loading||matching)return
    if(!manual)return void measure({mode:'auto',seed:pixel})
    const clicks=marks.slice()
    const index=clicks.findIndex(p=>p.camera===pixel.camera)
    if(index<0)clicks.push(pixel)
    else clicks[index]=pixel
    if(clicks.length===1){
      setFailure('')
      select({marks:clicks})
    }else void measure({mode:'manual',clicks})
  }

  async function measure(query:PointQuery){
    if(!frame||controlling||loading||matching)return
    setFailure('')
    const automatic=query.mode==='auto'
    const seed=automatic&&typeof query.seed==='object'?query.seed:undefined
    const pendingMarks=automatic?(seed?(manual?marks:[seed]):[]):query.clicks
    const request={marks:pendingMarks,matching:true}
    select(request)
    const finish=(next:Selection)=>select(current=>current===request?next:current)
    try {
      const result=demo?locate(demo,query):await local.current?.point(query)
      if(!result)throw Error('请先采集一组画面')
      const {target,marks:matched}=result
      const snapped=!!seed&&Math.hypot(matched[0].u-seed.u,matched[0].v-seed.v)>.5
      finish({marks:matched,automatic,snapped,reading:{target,left:frame.left,right:frame.right}})
    } catch(error){
      finish({marks:manual?pendingMarks:[],error:error instanceof Error?error.message:'无法定位选点'})
    }
  }
  if(!visible)return null
  const badge=pending?'申请控制中':controlling?'已使能':demo?'模拟场景':frame?'本地锁定':previewing?'仅预览 · 不可测量':!s?'未连接':'只读'
  const error=controlling?blocked:failure?(frame?'更新失败，已保留原图。':'')+failure:selection.error||(!frame&&blocked)
  const tip=loading?'正在采集新的同步画面，请保持机器人与场景静止':matching?'正在核对各视角中的特征…':
    selection.automatic?`${selection.snapped?'已吸附到附近特征，':''}${marks.length} 个视角匹配到同一点。请核对十字标记是否在目标上。`:
    manual?(anchor?`可点“自动补点”，以${cameraNames[anchor.camera]}的标记为准匹配其他画面`:
      '在任一画面标记一个点，再自动补点或手动选择其他视角'):
    '点击目标附近即可匹配，或点“自动选点”让控制台选一个清晰特征'
  return <>
    <section className="panel vision-work">
      <div className="vision-tools">
        <h2><Crosshair/>单点测距</h2>
        <span className={'badge'+(controlling||previewing?' amber':frame?' green':'')}>{badge}</span>
        <div className="push"/>
        {simulate?<button className="btn primary" onClick={simulate}>模拟练习</button>:<>
          <button className="btn" disabled={loading||matching||(!marks.length&&!selection.error)} onClick={clear}><X/>清除选点</button>
          <button className="btn primary" disabled={!!blocked||loading||loadingModel||matching} onClick={acquire}
            title={blocked||'采集新的同步画面，成功后替换旧画面与选点'}>
            <RefreshCw className={loading?'spin':''}/>重新采集</button>
        </>}
      </div>
      <div className="vision-modes">
        <div role="group" aria-label="测量方式">
          {['单击匹配','多图选点'].map((label,i)=><button key={label} aria-pressed={manual===!!i}
            disabled={loading||matching} onClick={()=>{if(manual!==!!i){setManual(!!i);clear()}}}>{label}</button>)}
        </div>
        <button className="auto-feature" disabled={loading||matching||!frame||controlling}
          title={anchor?`以${cameraNames[anchor.camera]}的标记为准，替换其他视角的选点`:zoom?'从放大的画面选择一个共视特征':'从四路画面中寻找一个可测量的共视特征'}
          onClick={()=>measure({mode:'auto',seed:anchor??zoom??undefined})}>
          <ScanSearch size={16}/>{anchor?'自动补点':'自动选点'}
        </button>
        {frame&&<span className="push" title={demo?'模拟画面':`四路最大时间差 ${frame.skewMs.toFixed(2)} ms`}>
          {demo?'模拟工作台':<time dateTime={new Date(frame.capturedAt).toISOString()}>
            {new Date(frame.capturedAt).toLocaleTimeString('zh-CN',{hour12:false})} 拍摄</time>} · 非实时
        </span>}
      </div>
      <div className={'vision-grid'+(zoom?' single':'')}>
        {cameras.map(camera=><CameraTile key={camera} frame={frame} preview={previewing?preview[camera]:undefined} camera={camera} zoom={zoom} setZoom={setZoom}
          match={marks[0]?.camera===camera?'source':selection.automatic?'matched':undefined}
          pixel={marks.find(p=>p.camera===camera)} loading={loading} pick={pick} failed={()=>setFailure('无法显示原图，请重新采集')}/>)}
      </div>
      <div className={'vision-hint'+(error?' warn':'')} role="status">
        {loading||matching?<LoaderCircle className="spin"/>:<Focus/>}{error||tip}
      </div>
    </section>
    <Results reading={reading} marks={marks}/>
  </>
}

function CameraTile({frame,preview,camera,zoom,setZoom,pixel,match,loading,pick,failed}:{
  frame?:Snapshot,preview?:string,camera:CameraId,zoom:CameraId|null,setZoom:(id:CameraId|null)=>void,
  pixel?:Pixel,match?:'source'|'matched',loading?:boolean,pick:(p:Pixel)=>void,failed:()=>void
}){
  const [width,height]=frame?.sizes[camera]??[1,1]
  const active=pixel?.camera===camera
  const nearTop=active&&pixel.v<height*.27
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
  return <div className={'vision-tile'+(active?' selected '+(match??'manual'):'')+(nearTop?' marker-high':'')} hidden={!!zoom&&zoom!==camera}>
    {frame?<img key={frame.id} src={frame.images[camera]} alt={label+'测量快照'} draggable={false} onClick={click}
      onError={failed} onLoad={({currentTarget:img})=>{
        if(img.naturalWidth!==width||img.naturalHeight!==height)failed()
      }}/>:preview?<img className="vision-preview" src={preview} alt={label+'预览'} draggable={false}/>:loading?<LoaderCircle className="spin"/>:<CameraOff/>}
    {active&&<svg className="point-marker" viewBox={`0 0 ${width} ${height}`} aria-hidden="true">
      <g transform={`translate(${pixel.u} ${pixel.v}) scale(${width/(zoom?900:460)})`} stroke="white" strokeWidth="2" fill="none">
        <circle r="10"/><path d="M-17 0H-5M5 0H17M0-17V-5M0 5V17"/><circle r="3" fill="#ff9e25" stroke="none"/>
      </g>
    </svg>}
    <span>{label}{active&&match&&<small>{match==='source'?'选定点':'已匹配'}</small>}</span>
    <button aria-label={zoom?'恢复四宫格':'放大'+label} disabled={!frame&&!preview&&!zoom} onClick={()=>setZoom(zoom?null:camera)}>
      {zoom?<Grid2X2/>:<Maximize2/>}
    </button>
  </div>
}

function Results({reading,marks}:{reading?:Reading,marks:Pixel[]}){
  const source=marks.length===1?cameraNames[marks[0].camera]:marks.length?`${marks.length} 个视角`:''
  const axes=['X','Y','Z']
  return <section className="panel point-results" aria-label="测量结果">
    <h2><ScanLine/>测量结果<small className="push">{source?source+' · ':''}mm</small></h2>
    <h3>拍摄时目标坐标 <small>base_link</small></h3>
    <div className="point-coordinates">
      {axes.map((axis,i)=><div key={axis}><span>{axis}</span><strong>{reading?Math.round(reading.target[i]*1000):'—'}</strong></div>)}
    </div>
    <h3>拍摄时距夹爪原点 <small>直线距离</small></h3>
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
