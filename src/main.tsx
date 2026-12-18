import {useCallback,useEffect,useLayoutEffect,useRef,useState} from 'react'
import {createRoot} from 'react-dom/client'
import {Activity, ChevronRight, ClipboardList, Gamepad2, OctagonPause, PlugZap, Power, Unplug, X, Terminal, LoaderCircle} from 'lucide-react'
import {Viewport} from './Viewport'
import {Controls,bindings,type Tool} from './Controls'
import {ArmDialog,ConnectDialog,Device,Diagnostics,Logs} from './Panels'
import {angular,speedLevels,directionNames,simulate,simulated,motionBusy,precisionReady,type Group,type Side,type Status,type Direction,type Command,type Entry,type Level,type Login,type StepOp,type PausePhase} from './protocol'
import {version} from '../package.json'
import './style.css'
import './motion.css'

const tabs=[['操控台',Gamepad2],['设备诊断',Activity],['操作记录',ClipboardList]] as const
const PAUSE_AFTER_MS=350
type Alert = {toast?:string, cause?:string, brakeWarning?:string, fault?:boolean}
function staleStatus(s:Status):Status {
  return {...s,torso:null,mode:null,hdas:null,
    data:{...s.data,ros:{online:false,control_ready:false,feedback_age_s:{}}}}
}
function App(){
  const [page,setPage]=useState(0)
  const [dialog,setDialog]=useState<'login'|'arm'|null>(null)
  const [link,setLink]=useState<'offline'|'connecting'|'online'|'demo'>('offline')
  const [host,setHost]=useState('')
  const [username,setUsername]=useState('')
  const [s,setStatus]=useState<Status|null>(null)
  const [tool,setTool]=useState<Tool>('底盘')
  const [group,setGroup]=useState<Group>('left')
  const [side,setSide]=useState<Side>('left')
  const [showJoints,setShowJoints]=useState(true)
  const [distance,setDistance]=useState(false)
  const waiting=useRef<{op:StepOp,stamp:number}|null>(null)
  const awaitingReadOnly=useRef(false)
  const inControls=useRef(true),focused=useRef(document.hasFocus())
  const foreground=useCallback(()=>inControls.current&&focused.current&&!document.hidden,[])
  const [pausePhase,setPausePhase]=useState<PausePhase|null>(null)
  const paused=useRef<{neutralStamp:number|null}|null>(null)
  const changePause=useCallback((phase:PausePhase|null,neutralStamp:number|null=null)=>{
    paused.current=phase?{neutralStamp}:null
    setPausePhase(phase)
  },[])
  const [loading,setLoading]=useState(false)
  const [speed,setSpeed]=useState(.03)
  const [dir,setDir]=useState<Direction>('stop')
  const [busy,setBusy]=useState(false)
  const [pending,setPending]=useState(false)
  const [entries,setEntries]=useState<Entry[]>([])
  const [alert,setAlert]=useState<Alert|null>(null)
  const {toast,cause,brakeWarning}=alert??{}
  const latest=useRef<Status|null>(null), demo=useRef(false), armed=useRef(false), requested=useRef(false)
  const held=useRef({id:'',dir:'stop' as Direction})
  const keysDown=useRef(new Set<string>())
  const rate=useRef(.03)
  const lastUpdate=useRef(0),busyTimer=useRef(0),pendingTimer=useRef(0)
  const online=link==='online', practice=link==='demo', connecting=link==='connecting'
  const enabled=!!s?.enabled
  const pauseLabel=pausePhase==='requested'?'等待暂停确认':pausePhase?'控制已暂停':''
  const canEnable=!!s&&!enabled&&!pending&&!s.reason&&!loading
  const resetControls=useCallback(()=>{
    rate.current=.03
    setSpeed(.03);setDistance(false);setGroup('left');setSide('left');setTool('底盘');setShowJoints(true)
  },[])
  const log=useCallback((message:string,level:Level='info')=>{
    const entry={message:(demo.current?'[模拟] ':'')+message,time:new Date().toLocaleTimeString('zh-CN',{hour12:false}),level}
    setEntries(items=>[entry,...items].slice(0,300))
    if(level!=='info')setAlert(prev=>prev?.cause||prev?.brakeWarning?prev:{toast:message})
  },[])
  const report=useCallback((txt:string)=>log(txt,'error'),[log])
  const clearNotice=useCallback(()=>setAlert(null),[])
  const showCause=useCallback((reason:string,fault=false)=>{
    setAlert(prev=>prev?.fault?prev:{cause:reason,brakeWarning:prev?.brakeWarning,fault})
  },[])
  useLayoutEffect(()=>{
    if(!alert)return
    // A repeated warning starts a new display period. Status updates, log
    // entries and warnings hidden behind a safety fault never extend it.
    const timer=window.setTimeout(()=>setAlert(current=>current===alert?null:current),5000)
    return ()=>clearTimeout(timer)
  },[alert])
  const clearWaiting=useCallback(()=>{
    waiting.current=null
    clearTimeout(busyTimer.current)
    setBusy(false)
  },[])
  const cancelInput=useCallback(()=>{
    held.current={id:'',dir:'stop'}
    setDir('stop')
    clearWaiting()
  },[clearWaiting])
  const suspend=useCallback(()=>{
    awaitingReadOnly.current=true
    setDialog(null)
    // Keep the loaded model, but invalidate all measurements and controls.
    setStatus(prev=>prev&&{...staleStatus(prev),enabled:false,reason:'等待机器人确认只读状态，请现场确认停车。'})
  },[])
  const accept=useCallback((status:Status|null)=>{
    // Queued enabled frames after a stop cannot restore the previous session.
    if(status&&!demo.current&&status.stamp<=(latest.current?.stamp??-1))return
    if(status&&awaitingReadOnly.current&&(status.enabled||status.data.state.mode!=='disarmed'))return
    awaitingReadOnly.current=false
    lastUpdate.current=performance.now()
    latest.current=status
    if(status?.enabled && !requested.current && !armed.current){
      suspend()
      if(!demo.current)window.robot?.command({op:'stop'})
      return
    }
    if(status?.enabled && !armed.current){
      log('本机已使能，请保持对机器人及周边的观察')
      setPending(false)
      clearTimeout(pendingTimer.current)
    }
    if(armed.current&&!status?.enabled)requested.current=false
    armed.current=!!status?.enabled
    if(!status?.enabled){
      cancelInput()
      changePause(null)
    }else if(status.data.state.control_paused){
      // Only a newly received pause acknowledgement in the foreground can
      // authorize a neutral heartbeat. Never reuse a previous direction.
      cancelInput()
      const resume=foreground()&&status.data.ros.online
      changePause('confirmed',resume?status.stamp:null)
      if(resume)window.robot?.command({op:'pulse',dir:'stop',speed:rate.current,stamp:status.stamp})
    }else if(paused.current){
      const neutral=paused.current.neutralStamp
      if(neutral!==null&&status.stamp>neutral&&status.data.state.control_paused===false&&
        foreground()&&status.data.ros.online&&!status.reason&&!motionBusy(status))changePause(null)
    }else if(motionBusy(status))clearWaiting()
    setStatus(status)
  },[cancelInput,changePause,clearWaiting,foreground,log,suspend])
  const send=useCallback((c:Command)=>{
    if(demo.current){
      if(latest.current)accept(simulate(latest.current,c))
    }else if(c.op==='stop'||(latest.current&&performance.now()-lastUpdate.current<PAUSE_AFTER_MS)){
      window.robot?.command({...c,stamp:latest.current?.stamp})
    }
  },[accept])
  const stop=useCallback((reason='操作员停止',sentByDesktop=false)=>{
    cancelInput()
    changePause(null)
    const active=armed.current||requested.current
    requested.current=false
    armed.current=false
    setPending(false)
    clearTimeout(pendingTimer.current)
    if(active){
      if(!demo.current){
        suspend()
        showCause(reason)
      }
      if(!sentByDesktop)send({op:'stop'})
      log(reason+'，已请求停控并释放本机控制')
    }
  },[cancelInput,changePause,log,send,showCause,suspend])
  const pause=useCallback((reason:string,sentByDesktop=false)=>{
    if(!armed.current||demo.current){
      if(requested.current)stop(reason)
      return
    }
    cancelInput()
    // Re-pause if a previous neutral heartbeat could already be in flight.
    if(paused.current&&paused.current.neutralStamp===null)return
    changePause('requested')
    if(!sentByDesktop)window.robot?.command({op:'pause'})
    const message=reason+'，已请求暂停运动，请现场确认停稳。'
    showCause(message)
    log(message,'warn')
  },[cancelInput,changePause,log,showCause,stop])
  const checkFeedback=useCallback(()=>{
    if(demo.current||!latest.current||awaitingReadOnly.current)return false
    const age=performance.now()-lastUpdate.current
    if(armed.current&&age>=PAUSE_AFTER_MS){
      pause('界面反馈延迟')
      setStatus(prev=>prev?.data.ros.online?staleStatus(prev):prev)
      return true
    }
    if(age<=550)return false
    const message='界面超过 550 ms 未收到状态反馈，请现场确认停车'
    if(requested.current)stop(message)
    else suspend()
    showCause(message)
    log(message,'warn')
    return true
  },[log,pause,showCause,stop,suspend])
  const go=useCallback((next:number)=>{
    inControls.current=next===0
    if(next!==0)pause('离开操控台')
    setPage(next)
  },[pause])
  function reviewLatest(){
    if(!enabled)return go(2)
    const message=entries[0]?.message
    if(message)setAlert(prev=>prev?.fault||prev?.brakeWarning?prev:{toast:message})
  }
  const pulse=useCallback(()=>{
    if(!armed.current||!requested.current||paused.current||(!demo.current&&!foreground()))return
    send({op:'pulse',speed:rate.current,dir:held.current.dir})
  },[foreground,send])
  const press=useCallback((d:Direction,id:string)=>{
    if(!armed.current||!requested.current||held.current.id||waiting.current||motionBusy(latest.current)||distance||page!==0||tool!=='底盘'||dialog)return
    if(paused.current||(!demo.current&&!foreground())||checkFeedback())return
    clearNotice()
    held.current={id,dir:d}
    setDir(d)
    pulse()
    log(directionNames[d]+' · '+(d.startsWith('turn')?angular[speedLevels.indexOf(rate.current)]+' rad/s':rate.current+' m/s'))
  },[checkFeedback,clearNotice,dialog,distance,foreground,page,pulse,tool,log])
  const release=useCallback((id:string)=>{
    if(held.current.id!==id)return
    held.current={id:'',dir:'stop'}
    setDir('stop')
    pulse()
    log('松开方向键，已请求零速')
  },[pulse,log])
  useEffect(()=>{
    log('控制台就绪，等待连接机器人')
    window.robot?.defaults().then(config=>{
      if(config){setHost(config.host);setUsername(config.username)}
    }).catch(()=>report('读取设备配置失败'))
    let feedbackTimer:number|undefined
    let lastNeutralReply=-Infinity
    const remove=window.robot?.listen(msg=>{
      if(demo.current)return
      if(msg.type==='closed'){
        clearTimeout(feedbackTimer)
        clearTimeout(pendingTimer.current)
        accept(null);resetControls();setLink('offline');setPending(false);requested.current=false;setDialog(null)
        const detail=msg.reason||'已断开连接'
        if(msg.reason)setAlert(prev=>({...prev,cause:prev?.cause?prev.cause+' · '+detail:detail}))
        log(detail,msg.reason?'error':'info')
      }else if(msg.type==='status'){
        // A queued status can arrive before the timer after a UI stall.
        // Detect the gap before accepting it as the next fresh reading.
        checkFeedback()
        if(!latest.current)log('SSH 已就绪，正在订阅 ROS 2 反馈')
        if(!latest.current?.data.ros.online && msg.data.ros.online)log('已收到本体反馈，当前为只读模式')
        setLink('online')
        accept(msg)
        if(latest.current===msg){
          clearTimeout(feedbackTimer)
          if(armed.current)feedbackTimer=window.setTimeout(checkFeedback,PAUSE_AFTER_MS)
          // A fresh status need not wait for the next timer tick to be acknowledged.
          // Only an operator input or its hold timer can send a nonzero direction.
          if(armed.current&&requested.current&&foreground()&&!paused.current&&!held.current.id&&
             !msg.reason&&msg.data.ros.online&&msg.data.state.control_paused===false){
            pulse()
            lastNeutralReply=performance.now()
          }
        }
      }else{
        const request=waiting.current
        if(msg.level==='warn'&&msg.code==='plan_rejected'&&request&&
          msg.op===request.op&&msg.stamp===request.stamp){
          // Only a matching "never started" response releases this wait.
          clearWaiting()
          showCause(msg.message)
        }else if(msg.level==='warn'&&msg.code==='native_pause'){
          pause(msg.message,true)
          return
        }else if(msg.level==='warn'&&msg.code==='native_stop'){
          stop(msg.message,true)
          return
        }else if(msg.level==='warn'&&msg.code==='stop_unconfirmed'){
          // Preserve the hardware warning alongside the guard's original fault.
          stop('停控结果待现场确认',true)
          setAlert(prev=>({...prev,brakeWarning:msg.message}))
        }else if(msg.level==='error'){
          stop(msg.message)
          showCause(msg.message,true)
        }
        log(msg.message,msg.level)
      }
    })
    const hidden=()=>{if(document.hidden)pause('页面已隐藏')}
    const blur=()=>{focused.current=false;pause('窗口失焦')}
    const focus=()=>{focused.current=true}
    const leave=()=>stop('页面已关闭')
    window.addEventListener('blur',blur)
    window.addEventListener('focus',focus)
    document.addEventListener('visibilitychange',hidden)
    window.addEventListener('pagehide',leave)
    const timer=setInterval(()=>{
      checkFeedback()
      if(armed.current&&(demo.current||held.current.id||performance.now()-lastNeutralReply>=80))pulse()
    },80)
    return ()=>{
      clearInterval(timer);clearTimeout(feedbackTimer);remove?.()
      window.removeEventListener('blur',blur)
      window.removeEventListener('focus',focus)
      document.removeEventListener('visibilitychange',hidden)
      window.removeEventListener('pagehide',leave)
    }
  },[accept,checkFeedback,pause,pulse,stop,log,report,resetControls,clearWaiting,showCause])
  useEffect(()=>{
    function keydown(e:KeyboardEvent){
      if(e.key==='Escape'){stop('按下 Esc');return}
      if(e.repeat&&(e.key==='Enter'||e.key===' ')&&e.target instanceof HTMLButtonElement){e.preventDefault();return}
      if(dialog||e.repeat||e.altKey||e.ctrlKey||e.metaKey||e.shiftKey||e.target instanceof HTMLInputElement)return
      const key=e.key.toLowerCase()
      if(Object.hasOwn(bindings,key)&&!keysDown.current.has(key)){
        keysDown.current.add(key)
        press(bindings[key],key)
      }
    }
    const keyup=(e:KeyboardEvent)=>{
      const key=e.key.toLowerCase()
      keysDown.current.delete(key)
      release(key)
    }
    window.addEventListener('keydown',keydown);window.addEventListener('keyup',keyup)
    return ()=>{window.removeEventListener('keydown',keydown);window.removeEventListener('keyup',keyup)}
  },[press,release,dialog,stop])
  function login(opts:Login){
    setDialog(null)
    if(!window.robot){report('请在 R1 Console 桌面应用中连接真机');return}
    resetControls()
    setHost(opts.host);setUsername(opts.username);setLink('connecting')
    clearNotice()
    log('正在通过 SSH 连接机器人')
    window.robot.connect(opts)
  }
  function startDemo(){
    if(link!=='offline')return
    resetControls()
    demo.current=true
    setLink('demo');clearNotice()
    accept(simulated())
    log('已进入本地练习，所有操作仅影响模拟数据')
  }
  function disconnect(){
    stop('主动断开连接')
    if(demo.current){
      accept(null)
      log('退出本地模拟')
      demo.current=false
      setLink('offline')
    }else window.robot?.disconnect()
    resetControls()
  }
  function enable(){
    if(!canEnable||page!==0||awaitingReadOnly.current)return
    clearNotice()
    setDialog(null)
    setPending(true);requested.current=true
    pendingTimer.current=window.setTimeout(()=>{if(!armed.current&&requested.current)stop('使能未获确认，已取消请求')},1800)
    log('申请控制权')
    send({op:'arm'})
  }
  function step(c:Command){
    if(!armed.current||!requested.current||waiting.current||motionBusy(latest.current)||held.current.id||
      page!==0||dialog||c.op==='pulse'||c.op==='arm'||c.op==='stop'||c.op==='pause')return
    if(paused.current||(!demo.current&&!foreground())||checkFeedback())return
    if(!latest.current||!precisionReady(latest.current,c.op,c.op==='step'?side:c.arm))return
    if(!demo.current){
      const age=performance.now()-lastUpdate.current
      if(age>=300){
        const message='反馈延迟，本次动作未发送，请等待反馈恢复。'
        showCause(message)
        log(message,'warn')
        return
      }
      clearNotice()
      waiting.current={op:c.op,stamp:latest.current.stamp}
      setBusy(true)
      clearTimeout(busyTimer.current)
      busyTimer.current=window.setTimeout(()=>{
        if(waiting.current)pause('未收到运动确认')
      },700)
    }
    send(c)
    if(c.op==='step'){
      log(`请求底盘${directionNames[c.dir]} ${c.mm} mm`)
      return
    }
    const name=c.arm==='left'?'左':'右'
    if(c.op==='ee'){
      log(`请求${name}臂末端 ${c.axis.toUpperCase()} ${c.mm>0?'+':''}${c.mm} mm · 峰值上限 ${c.speed_mm_s} mm/s`)
    }else log(name+(c.op==='grip'?'夹爪开度':'臂 J'+c.joint)+' 请求 '+(c.delta>0?'+':'')+c.delta+(c.op==='grip'?'%':'°'))
  }
  function selectTool(t:Tool){
    setTool(t)
    if(t==='机械臂'||t==='末端'){setGroup(side);setShowJoints(true)}
  }
  function selectSide(v:Side){
    setSide(v)
    if(tool!=='夹爪'){setGroup(v);setShowJoints(true)}
  }
  return <div className="shell">
    <header>
      <div className="brand"><svg viewBox="0 0 36 36" fill="none"><rect width="36" height="36" rx="10" fill="#2465ed"/><path d="M9 26V10h12a5 5 0 0 1 0 10H9m10 0 7 6" stroke="white" strokeWidth="3.2" strokeLinejoin="round" strokeLinecap="round"/></svg>R1 Console</div>
      <nav>{tabs.map(([label,Icon],i)=><button key={label} className={i===page?'active':''} onClick={()=>go(i)}><Icon/>{label}</button>)}</nav>
      <div className="connection">
        <span className={'indicator '+(practice||pausePhase?'warning':online?'good':'')}><i/>{practice?'模拟模式':online?(s?.data.ros.online?pauseLabel||'真机在线':'等待反馈'):connecting?'连接中':'未连接'}</span>
        {link==='offline'?<button className="btn primary" onClick={()=>setDialog('login')}><PlugZap/>连接机器人</button>:
          <button className="btn" onClick={disconnect}>{connecting?<LoaderCircle className="spin"/>:practice?<Unplug/>:<Power/>}{practice?'退出模拟':connecting?'取消连接':'断开连接'}</button>}
        <button title="仅停止本机控制，紧急情况请使用物理急停" disabled={!enabled&&!pending} className="btn danger" onClick={()=>stop()}><OctagonPause/>停止控制<kbd>Esc</kbd></button>
      </div>
    </header>
    {practice&&<div className="demo-banner">模拟练习 · 仅演示操作与数值变化，不连接真机</div>}
    <main>
      <div hidden={page!==0} className="workspace">
        <Device s={s} host={host} demo={practice} simulate={startDemo} diagnose={()=>go(1)}
          group={group} selectGroup={setGroup} showJoints={showJoints} onShowJoints={setShowJoints}/>
        <Viewport status={s} online={online} pending={pending||awaitingReadOnly.current} visible={page===0} report={report} onBusy={setLoading}/>
        <Controls key={link} status={s} demo={practice} dir={dir} speed={speed} canEnable={canEnable}
          pausePhase={pausePhase} busy={!!pausePhase||busy||motionBusy(s)}
          side={side} onSide={selectSide} distance={distance} onDistance={setDistance}
          onSpeed={v=>{rate.current=v;setSpeed(v)}} onPress={press} onRelease={release} onEnable={()=>practice?enable():setDialog('arm')}
          stop={()=>stop()} onStep={step} tool={tool} onTool={selectTool}/>
      </div>
      {page===1&&<Diagnostics s={s} demo={practice} pausePhase={pausePhase}/>}
      {page===2&&<Logs entries={entries}/>}
    </main>
    <footer><Terminal/><button className={'recent '+entries[0]?.level} onClick={reviewLatest}
      title={enabled?'在操控台查看最近一条消息':'查看操作记录'}><time>{entries[0]?.time}</time><span>{entries[0]?.message}</span><ChevronRight/></button>
      <span className="push">ROS 2 Humble</span><i/>SDK {s?.sdk||'—'}<i/>R1 Console v{version}
    </footer>
    {(cause||brakeWarning||toast)&&<div role="alert" className={'toast'+(cause||brakeWarning?' control-notice':'')}>
      <div>{(cause||brakeWarning)&&<strong>{!online?'SSH 未连接或已断开':enabled?'SSH 在线 · '+(pauseLabel||'保持使能'):
        awaitingReadOnly.current?'SSH 会话保留 · 等待停控确认':'SSH 在线 · 当前只读'}</strong>}
        {cause||(!brakeWarning&&toast)}{brakeWarning&&<strong>{brakeWarning}</strong>}</div>
      <button className="icon-btn" onClick={clearNotice} aria-label="关闭通知"><X/></button></div>}
    {dialog==='login'&&<ConnectDialog host={host} username={username} close={()=>setDialog(null)} login={login}/>}
    {dialog==='arm'&&<ArmDialog close={()=>setDialog(null)} allowed={canEnable} host={host} confirm={enable}/>}
  </div>
}
createRoot(document.getElementById('root')!).render(<App/>)
