import {useEffect, useLayoutEffect, useMemo, useRef, useState, type MouseEvent, type KeyboardEvent} from 'react'
import {CameraOff,Layers,Focus,Grid2X2,LoaderCircle,Maximize2,RefreshCw,ScanLine,ScanSearch,X} from 'lucide-react'
import {cameraNames,fresh,motionBusy,type CameraId,type Reading,type Snapshot,type Status,type XYZ} from './protocol'
import {createDemo} from './measurementDemo'
import {LocalMeasurement} from './localMeasurement'
import {headGuide,Projection} from './pointMatcher'
import {DepthView,useDepth,type DepthPick} from './DepthView'
import {locate,type Pixel,type PointQuery} from './triangulate'
import './vision.css'
import './depth.css'

const cameras=Object.keys(cameraNames) as CameraId[]
type Selection = {marks:Pixel[], reading?:Reading, error?:string, matching?:boolean,
  automatic?:boolean, snapped?:boolean, refined?:boolean, depth?:DepthPick}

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

// Only observed correspondences are used to solve the point. Projection
// into the other views is an optional geometric cross-check, not a match.
function projectReferences(frame:Snapshot,target:XYZ,marks:Pixel[],demo:ReturnType<typeof createDemo>|null){
  const points:Partial<Record<CameraId,Pixel>>={}
  for(const camera of cameras){
    if(marks.some(p=>p.camera===camera))continue
    try{
      const [u,v]=demo?demo.project(camera,target):new Projection(camera,frame.lenses![camera]).pixel(target)
      const [width,height]=frame.sizes[camera]
      if(u>=0&&u<width&&v>=0&&v<height)points[camera]={camera,u,v}
    }catch{ /* Outside the calibrated field of view. */ }
  }
  return points
}

function leftCamera(frame:Snapshot,demo:ReturnType<typeof createDemo>|null){
  if(demo){
    const ray=demo.ray('head_left',demo.width/2,demo.height/2)
    return {origin:ray.origin,axis:ray.direction}
  }
  if(frame.lenses)return new Projection('head_left',frame.lenses.head_left)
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
  const [depthMode,setDepthMode]=useState(false)
  const [showReferences,setShowReferences]=useState(false)
  const [selection,select]=useState<Selection>({marks:[]})
  const {marks,reading,matching}=selection
  const blocked=useCaptureBlock(s,pending,received)
  const controlling=!!(pending||s?.enabled||(s&&s.data.state.mode!=='disarmed')||motionBusy(s))
  const previewing=visible && !!s && !demo && !controlling && !loadingModel && !frame && !loading && !!(failure||blocked)
  const preview=usePreview(previewing)
  const depthActive=depthMode&&!!frame
  const depth=useDepth(frame,depthActive&&visible&&!controlling)
  const refs=useMemo(()=>showReferences&&frame&&reading&&!depthActive?
    projectReferences(frame,reading.target,marks,demo):{},[showReferences,frame,reading,marks,demo,depthActive])
  const camera=useMemo(()=>frame?leftCamera(frame,demo):undefined,[frame,demo])
  const compare=useMemo(()=>{
    if(!depthActive||!depth?.map||!frame||!reading||selection.depth)return
    const p=projectReferences(frame,reading.target,[],demo).head_left
    if(!p)return
    const [w,h]=frame.sizes.head_left
    return {x:Math.min(depth.map.width-1,Math.floor((p.u+.5)*depth.map.width/w)),
      y:Math.min(depth.map.height-1,Math.floor((p.v+.5)*depth.map.height/h))}
  },[depthActive,depth,frame,reading,selection.depth,demo])
  const cancel=useRef<(()=>void)|null>(null)
  const local=useRef<LocalMeasurement|null>(null)
  const started=useRef(false)

  function clear(){
    select({marks:[]})
    setShowReferences(false)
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
      setDepthMode(false)
      clear()
    }
  },[visible,controlling,!!s,setFrame])

  // Corrections replace a mark in place: the first selected camera stays
  // the reference even if a later manual correspondence was incorrect.
  const anchor=manual?marks[0]:undefined
  const headPair=manual&&marks.length===2&&marks.every(p=>p.camera.startsWith('head'))
  const guide=useMemo(()=>anchor&&frame&&!selection.automatic?headGuide(anchor,frame.lenses,demo):null,
    [anchor,frame,demo,selection.automatic])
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
    const automatic=query.mode!=='manual'
    const seed=query.mode==='auto'&&typeof query.seed==='object'?query.seed:undefined
    const pendingMarks=query.mode==='auto'?(seed?(manual?marks:[seed]):[]):query.clicks
    // Retrying the same user marks must never erase a valid manual result.
    // Moving a mark or measuring a new object must never inherit that result.
    const previous=automatic&&manual&&selection.reading?selection:undefined
    const request={...previous,marks:pendingMarks,matching:true,error:undefined}
    select(request)
    const finish=(next:Selection)=>select(current=>current===request?next:current)
    try {
      const result=demo?locate(demo,query,demo.refine):await local.current?.point(query)
      if(!result)throw Error('请先采集一组画面')
      const {target,marks:matched}=result
      const snapped=!!seed&&Math.hypot(matched[0].u-seed.u,matched[0].v-seed.v)>.5
      finish({marks:matched,automatic,snapped,refined:query.mode==='refine',reading:{target,left:frame.left,right:frame.right}})
    } catch(error){
      const reason=error instanceof Error?error.message:'无法定位选点'
      if(previous)finish({...previous,error:(previous.automatic?'保留原测量':'保留手动估算')+' · '+reason})
      else finish({marks:manual?pendingMarks:[],error:reason})
    }
  }
  function switchView(toDepth:boolean){
    if(depthMode===toDepth)return
    setZoom(null)
    setDepthMode(toDepth)
    // Changing representation alone must not change the selected point.
    if(!marks.length&&selection.error)select({marks:[]})
  }
  function chooseDepth(hit:DepthPick){
    if(!frame||!depth?.map||controlling||loading)return
    const [width,height]=frame.sizes.head_left
    const {x,y,target}=hit.sample
    const u=(x+.5)*width/depth.map.width-.5,v=(y+.5)*height/depth.map.height-.5
    setFailure('')
    setManual(false)
    select({marks:[{camera:'head_left',u,v}],depth:hit,reading:{target,left:frame.left,right:frame.right}})
  }
  if(!visible)return null
  const badge=pending?'申请控制中':controlling?'已使能':demo?'模拟场景':frame?'本地锁定':previewing?'仅预览 · 不可测量':!s?'未连接':'只读'
  const error=controlling?blocked:failure?(frame?'更新失败，已保留原图。':'')+failure:
    (!(depthActive&&marks.length)&&selection.error)||(!frame&&blocked)
  const referenceTip=showReferences&&reading&&marks.length<4?(Object.keys(refs).length?
    '紫色虚线为预测投影，可能被遮挡，不参与测量。':'其余镜头没有可显示的投影。'):''
  const depthTip=selection.depth?
    `${selection.depth.byColor?'框内同色':selection.depth.to?'框选':'点选'}表面估算 · ${selection.depth.sample.support} 个有效采样 · 十字为实际取样点`:
    reading?(compare?'紫圈为四宫格选点的左目投影，右侧保留原读数。':'右侧保留四宫格读数，该点没有可用的左目投影。'):
    '框住杯子并留一圈背景，框中心对准杯身。透明或反光表面可能测到背景。'
  const tip=loading?'正在采集新的同步画面，请保持机器人与场景静止':matching?'正在核对各视角中的特征…':
    depthActive?depthTip:referenceTip?referenceTip:selection.depth?'十字为深度图取样点，可打开投影参考。':
    selection.refined?'双目精修完成，请核对左右目十字标记是否在同一处。':
    selection.automatic?`${selection.snapped?'已吸附到附近特征，':''}${marks.length} 个视角匹配到同一点。请核对十字标记是否在目标上。`:
    headPair?'左右目已给出手动估算，可点“双目精修”核对两处标记。':
    manual?(anchor?(guide?'沿另一目黄线找同一细节，方向键可逐像素微调。':'在另一画面标记同一处细节，方向键可微调位置。'):
      '先在头部左目和右目各点一次同一细节，或只点一个点再自动补点。'):
    '点击目标附近即可匹配，或点“自动选点”让控制台选一个清晰特征'
  return <>
    <section className="panel vision-work">
      <div className="vision-tools">
        <div role="group" aria-label="测量视图" className="vision-tabs">
          <button aria-pressed={!depthActive} onClick={()=>switchView(false)} disabled={loading||matching}><Grid2X2/>四宫格</button>
          <button aria-pressed={depthActive} onClick={()=>switchView(true)} disabled={!frame||loading||matching||controlling}><Layers/>深度图</button>
        </div>
        <span className={'badge'+(controlling||previewing?' amber':frame?' green':'')}>{badge}</span>
        <div className="push"/>
        {simulate?<button className="btn primary" onClick={simulate}>模拟练习</button>:<>
          <button className="btn" disabled={loading||matching||(!marks.length&&!selection.error)} onClick={clear}><X/>清除选点</button>
          <button className="btn primary" disabled={!!blocked||loading||loadingModel||matching} onClick={acquire}
            title={blocked||'采集新的同步画面，成功后替换旧画面与选点'}>
            <RefreshCw className={loading?'spin':''}/>重新采集</button>
        </>}
      </div>
      {depthActive?<DepthView key={frame.id} frame={frame} state={depth} choice={selection.depth} reference={compare} disabled={loading||controlling}
        onPick={chooseDepth} onError={error=>{setFailure('');select({marks:[],error})}}/>:<>
      <div className="vision-modes">
        <div role="group" aria-label="测量方式">
          {['单击匹配','多图选点'].map((label,i)=><button key={label} aria-pressed={manual===!!i}
            disabled={loading||matching} onClick={()=>{if(manual!==!!i){setManual(!!i);clear()}}}>{label}</button>)}
        </div>
        {headPair&&<button className="auto-feature" disabled={loading||matching||controlling}
          title="固定首点，在另一标记附近校正匹配位置" onClick={()=>measure({mode:'refine',clicks:marks})}>
          <ScanSearch size={16}/>双目精修
        </button>}
        {(!headPair||!reading)&&<button className="auto-feature" disabled={loading||matching||!frame||controlling}
          title={anchor?`以${cameraNames[anchor.camera]}的标记为准，替换其他视角的选点`:zoom?'从放大的画面选择一个共视特征':'从四路画面中寻找一个可测量的共视特征'}
          onClick={()=>measure({mode:'auto',seed:anchor??zoom??undefined})}>
          <ScanSearch size={16}/>{headPair?'仅用首点':anchor?'自动补点':'自动选点'}
        </button>}
        {reading&&marks.length<4&&<button className="show-references" aria-pressed={showReferences}
          disabled={loading||matching} onClick={()=>setShowReferences(v=>!v)}>投影参考</button>}
        {frame&&<span className="push" title={demo?'模拟画面':`四路最大时间差 ${frame.skewMs.toFixed(2)} ms`}>
          {demo?'模拟工作台':<time dateTime={new Date(frame.capturedAt).toISOString()}>
            {new Date(frame.capturedAt).toLocaleTimeString('zh-CN',{hour12:false})} 拍摄</time>} · 非实时
        </span>}
      </div>
      <div className={'vision-grid'+(zoom?' single':'')}>
        {cameras.map(camera=><CameraTile key={camera} manual={manual} frame={frame} preview={previewing?preview[camera]:undefined} camera={camera} zoom={zoom} setZoom={setZoom}
          guide={guide?.camera===camera?guide.segments:undefined} reference={refs[camera]}
          match={marks[0]?.camera===camera?'source':selection.automatic?'matched':undefined}
          pixel={marks.find(p=>p.camera===camera)} loading={loading} pick={pick} failed={()=>setFailure('无法显示原图，请重新采集')}/>)}
      </div>
      </>}
      <div className={'vision-hint'+(error?' warn':'')} role="status">
        {loading||matching?<LoaderCircle className="spin"/>:<Focus/>}{error||tip}
      </div>
    </section>
    <Results reading={reading} marks={marks} manual={manual&&!selection.automatic} camera={camera}
      depth={selection.depth} depthMode={depthActive}/>
  </>
}

function CameraTile({frame,preview,camera,zoom,setZoom,pixel,match,loading,pick,failed,manual,guide,reference}:{
  reference?:Pixel,guide?:[number,number][][],manual:boolean,frame?:Snapshot,preview?:string,camera:CameraId,zoom:CameraId|null,setZoom:(id:CameraId|null)=>void,
  pixel?:Pixel,match?:'source'|'matched',loading?:boolean,pick:(p:Pixel)=>void,failed:()=>void
}){
  const [width,height]=frame?.sizes[camera]??[1,1]
  const active=pixel?.camera===camera
  const nearTop=(pixel?.v??reference?.v??height)<height*.27
  const label=cameraNames[camera]
  const glass=useRef<HTMLCanvasElement>(null)
  function hideMagnifier(){if(glass.current)glass.current.hidden=true}
  function position(e:MouseEvent<HTMLImageElement>){
    const image=e.currentTarget
    if(!image.complete||image.naturalWidth!==width||image.naturalHeight!==height)return
    const rect=image.getBoundingClientRect()
    const scale=Math.min(rect.width/width,rect.height/height)
    const u=(e.clientX-rect.left-rect.width/2)/scale+width/2
    const v=(e.clientY-rect.top-rect.height/2)/scale+height/2
    if(u>=0&&u<width&&v>=0&&v<height)return {camera,u,v}
  }
  function click(e:MouseEvent<HTMLImageElement>){
    const p=position(e)
    if(p)pick(p)
  }
  // The loupe samples the original JPEG, not a screenshot of the scaled tile.
  function magnify(image:HTMLImageElement,p:Pixel|undefined){
    const canvas=glass.current
    if(!canvas)return
    canvas.hidden=!p
    if(!p)return
    canvas.classList.toggle('on-left',p.u>width/2)
    const ctx=canvas.getContext('2d')
    if(!ctx)return
    const n=canvas.width
    ctx.shadowBlur=0
    ctx.fillStyle='#182331'
    ctx.fillRect(0,0,n,n)
    ctx.drawImage(image,p.u-30,p.v-30,60,60,0,0,n,n)
    ctx.strokeStyle='#fff'
    ctx.lineWidth=3
    ctx.shadowColor='black'
    ctx.shadowBlur=4
    ctx.beginPath()
    for(const dir of [-1,1]){
      ctx.moveTo(n/2+dir*6,n/2);ctx.lineTo(n/2+dir*25,n/2)
      ctx.moveTo(n/2,n/2+dir*6);ctx.lineTo(n/2,n/2+dir*25)
    }
    ctx.stroke()
  }
  function nudge(e:KeyboardEvent<HTMLImageElement>){
    if(!manual||!pixel||!['ArrowLeft','ArrowRight','ArrowUp','ArrowDown'].includes(e.key))return
    e.preventDefault()
    e.stopPropagation()
    const u=pixel.u+Number(e.key==='ArrowRight')-Number(e.key==='ArrowLeft')
    const v=pixel.v+Number(e.key==='ArrowDown')-Number(e.key==='ArrowUp')
    if(u>=0&&u<width&&v>=0&&v<height){
      magnify(e.currentTarget,{camera,u,v})
      pick({camera,u,v})
    }
  }
  return <div className={'vision-tile'+(active?' selected '+(match??'manual'):'')+(nearTop?' marker-high':'')} hidden={!!zoom&&zoom!==camera}>
    {frame?<img key={frame.id} src={frame.images[camera]} alt={label+'测量快照'} draggable={false} onClick={click}
      tabIndex={manual?0:undefined} onKeyDown={nudge} onMouseMove={e=>magnify(e.currentTarget,position(e))}
      onMouseLeave={hideMagnifier} onBlur={hideMagnifier}
      onError={failed} onLoad={({currentTarget:img})=>{
        if(img.naturalWidth!==width||img.naturalHeight!==height)failed()
      }}/>:preview?<img className="vision-preview" src={preview} alt={label+'预览'} draggable={false}/>:loading?<LoaderCircle className="spin"/>:<CameraOff/>}
    {guide&&<svg className="epipolar-guide" viewBox={`0 0 ${width} ${height}`} aria-hidden="true">
      {guide.map((p,i)=><polyline key={i} points={p.map(([x,y])=>`${x.toFixed(2)},${y.toFixed(2)}`).join(' ')}
        fill="none" stroke="#ffdf57" strokeWidth="1.6" strokeDasharray="7 4" vectorEffect="non-scaling-stroke"/>)}
    </svg>}
    {frame&&manual&&<canvas key={'glass-'+frame.id} aria-hidden="true" hidden className="vision-magnifier" width={216} height={216} ref={glass}/>}
    {reference&&<svg className="projected-point" viewBox={`0 0 ${width} ${height}`} aria-label={label+'预测投影，未验证'}>
      <circle cx={reference.u} cy={reference.v} r={width/(zoom?64:32)} fill="none"
        stroke="#dfbcff" strokeWidth="2.5" strokeDasharray="5 3" vectorEffect="non-scaling-stroke"/>
    </svg>}
    {active&&<svg className="point-marker" viewBox={`0 0 ${width} ${height}`} aria-hidden="true">
      <g transform={`translate(${pixel.u} ${pixel.v}) scale(${width/(zoom?900:460)})`} stroke="white" strokeWidth="2" fill="none">
        <circle r="10"/><path d="M-17 0H-5M5 0H17M0-17V-5M0 5V17"/><circle r="3" fill="#ff9e25" stroke="none"/>
      </g>
    </svg>}
    <span>{label}{reference&&<small>预测投影</small>}{active&&match&&<small>{match==='source'?'选定点':'已匹配'}</small>}</span>
    <button aria-label={zoom?'恢复四宫格':'放大'+label} disabled={!frame&&!preview&&!zoom} onClick={()=>setZoom(zoom?null:camera)}>
      {zoom?<Grid2X2/>:<Maximize2/>}
    </button>
  </div>
}

function Results({reading,marks,manual,camera,depth,depthMode}:{
    reading?:Reading,marks:Pixel[],manual:boolean,camera?:{origin:XYZ,axis:XYZ},depth?:DepthPick,depthMode:boolean}){
  const relative=camera&&reading?reading.target.map((p,i)=>p-camera.origin[i]):null
  const z=depth?.sample.depth??(camera&&relative?relative.reduce((s,x,i)=>s+x*camera.axis[i],0):0)
  const range=depth?.sample.range??(relative?Math.hypot(...relative):0)
  const title=depth?(depth.to?'框选估算':'表面估算'):reading&&manual?'手动估算':depthMode&&reading?'四宫格读数':'测量结果'
  const source=marks.length===1?cameraNames[marks[0].camera]:marks.length?`${marks.length} 个视角`:''
  const axes=['X','Y','Z']
  return <section className="panel point-results" aria-label="测量结果">
    <h2><ScanLine/>{title}<small className="push">{source?source+' · ':''}mm</small></h2>
    {(camera||depthMode)&&<div className="camera-depth">
      <div title="目标沿左目光轴的前向分量">左目深度 Z <strong>{z>0?Math.round(z*1000):'—'}</strong></div>
      <div title="左目光心到目标点的直线距离">左目直距 <strong>{range>0?Math.round(range*1000):'—'}</strong></div>
    </div>}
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
