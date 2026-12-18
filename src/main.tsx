import {useCallback,useEffect,useLayoutEffect,useRef,useState} from 'react'
import {createRoot} from 'react-dom/client'
import {Activity, ChevronRight, ClipboardList, Gamepad2, OctagonPause, PlugZap, Power, Unplug, X, Terminal, LoaderCircle} from 'lucide-react'
import {Viewport} from './Viewport'
import {Controls,bindings,type Tool} from './Controls'
import {ArmDialog,ConnectDialog,Device,Diagnostics,Logs} from './Panels'
import {angular,speedLevels,directionNames,simulate,simulated,motionBusy,precisionReady,type Group,type Side,type Status,type Direction,type Command,type Entry,type Level,type Login,type StepOp} from './protocol'
import {version} from '../package.json'
import './style.css'
import './motion.css'

const tabs=[['操控台',Gamepad2],['设备诊断',Activity],['操作记录',ClipboardList]] as const
type Alert = {toast?:string, cause?:string, brakeWarning?:string, fault?:boolean}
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
  const rate=useRef(.03)
  const lastUpdate=useRef(0),busyTimer=useRef(0),pendingTimer=useRef(0)
  const online=link==='online', practice=link==='demo', connecting=link==='connecting'
  const enabled=!!s?.enabled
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
  const suspend=useCallback(()=>{
    awaitingReadOnly.current=true
    setDialog(null)
    // Keep the loaded model, but invalidate all measurements and controls.
    setStatus(prev=>prev&&{...prev,enabled:false,torso:null,mode:null,hdas:null,reason:'等待机器人确认只读状态，请现场确认停车。',
      data:{...prev.data,ros:{online:false,control_ready:false,feedback_age_s:{}}}})
  },[])
  const accept=useCallback((status:Status|null)=>{
    // Queued enabled frames after a stop cannot restore the previous session.
    if(status&&awaitingReadOnly.current&&(status.enabled||status.data.state.mode!=='disarmed'||
      status.stamp<=(latest.current?.stamp??-1)))return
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
    if(!status?.enabled||motionBusy(status))clearWaiting()
    if(!status?.enabled){
      held.current={id:'',dir:'stop'}
      setDir('stop')
    }
    setStatus(status)
  },[clearWaiting,log,suspend])
  const send=useCallback((c:Command)=>{
    if(demo.current){
      if(latest.current)accept(simulate(latest.current,c))
    }else if(c.op==='stop'||(latest.current&&performance.now()-lastUpdate.current<380)){
      window.robot?.command({...c,stamp:latest.current?.stamp})
    }
  },[accept])
  const stop=useCallback((reason='操作员停止',sentByDesktop=false)=>{
    held.current={id:'',dir:'stop'}
    setDir('stop')
    clearWaiting()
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
  },[clearWaiting,log,send,showCause,suspend])
  const go=useCallback((next:number)=>{
    if(next!==0)stop('离开操控台')
    setPage(next)
  },[stop])
  function reviewLatest(){
    if(!enabled)return go(2)
    const message=entries[0]?.message
    if(message)setAlert(prev=>prev?.fault||prev?.brakeWarning?prev:{toast:message})
  }
  const pulse=useCallback(()=>{
    if(!armed.current||!requested.current)return
    send({op:'pulse',speed:rate.current,dir:held.current.dir})
  },[send])
  const press=useCallback((d:Direction,id:string)=>{
    if(!armed.current||!requested.current||held.current.id||waiting.current||motionBusy(latest.current)||distance||page!==0||tool!=='底盘'||dialog)return
    clearNotice()
    held.current={id,dir:d}
    setDir(d)
    pulse()
    log(directionNames[d]+' · '+(d.startsWith('turn')?angular[speedLevels.indexOf(rate.current)]+' rad/s':rate.current+' m/s'))
  },[clearNotice,dialog,distance,page,pulse,tool,log])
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
    function checkFeedback(){
      if(demo.current||!latest.current||awaitingReadOnly.current||performance.now()-lastUpdate.current<=550)return
      // A stalled renderer must stop issuing commands, but only the main
      // process can judge the SSH channel's own 1500 ms telemetry deadline.
      const message='界面超过 550 ms 未收到状态反馈，请现场确认停车'
      if(armed.current||requested.current)stop(message)
      else suspend()
      showCause(message)
      log(message,'warn')
    }
    const remove=window.robot?.listen(msg=>{
      if(demo.current)return
      if(msg.type==='closed'){
        clearTimeout(pendingTimer.current)
        accept(null);resetControls();setLink('offline');setPending(false);requested.current=false;setDialog(null)
        const detail=msg.reason||'已断开连接'
        if(msg.reason)setAlert(prev=>({...prev,cause:prev?.cause?prev.cause+' · '+detail:detail}))
        log(detail,msg.reason?'error':'info')
      }else if(msg.type==='status'){
        checkFeedback()
        if(!latest.current)log('SSH 已就绪，正在订阅 ROS 2 反馈')
        if(!latest.current?.data.ros.online && msg.data.ros.online)log('已收到本体反馈，当前为只读模式')
        setLink('online')
        accept(msg)
      }else{
        const request=waiting.current
        if(msg.level==='warn'&&msg.code==='plan_rejected'&&request&&
          msg.op===request.op&&msg.stamp===request.stamp){
          // Only a matching "never started" response releases this wait.
          clearWaiting()
          showCause(msg.message)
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
    const hidden=()=>{if(document.hidden)stop('页面已隐藏')}
    const blur=()=>stop('窗口失焦')
    const leave=()=>stop('页面已关闭')
    window.addEventListener('blur',blur)
    document.addEventListener('visibilitychange',hidden)
    window.addEventListener('pagehide',leave)
    const timer=setInterval(()=>{
      checkFeedback()
      if(armed.current)pulse()
    },80)
    return ()=>{
      clearInterval(timer);remove?.()
      window.removeEventListener('blur',blur)
      document.removeEventListener('visibilitychange',hidden)
      window.removeEventListener('pagehide',leave)
    }
  },[accept,pulse,stop,log,report,resetControls,clearWaiting,showCause,suspend])
  useEffect(()=>{
    function keydown(e:KeyboardEvent){
      if(e.key==='Escape'){stop('按下 Esc');return}
      if(e.repeat&&(e.key==='Enter'||e.key===' ')&&e.target instanceof HTMLButtonElement){e.preventDefault();return}
      if(dialog||e.repeat||e.altKey||e.ctrlKey||e.metaKey||e.shiftKey||e.target instanceof HTMLInputElement)return
      const key=e.key.toLowerCase()
      if(Object.hasOwn(bindings,key))press(bindings[key],key)
    }
    const keyup=(e:KeyboardEvent)=>release(e.key.toLowerCase())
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
      page!==0||dialog||c.op==='pulse'||c.op==='arm'||c.op==='stop')return
    if(!latest.current||!precisionReady(latest.current,c.op,c.op==='step'?side:c.arm))return
    if(!demo.current){
      const age=performance.now()-lastUpdate.current
      if(age>550){stop('界面超过 550 ms 未收到状态反馈，请现场确认停车');return}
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
        if(waiting.current)stop('未收到运动确认')
      },700)
    }
    send(c)
    if(c.op==='step'){
      log(`请求底盘${directionNames[c.dir]} ${c.mm} mm`)
      return
    }
    const name=c.arm==='left'?'左':'右'
    if(c.op==='ee'){
      log(`请求${name}臂末端 ${c.axis.toUpperCase()} ${c.mm>0?'+':''}${c.mm} mm`)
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
        <span className={'indicator '+(practice?'warning':online?'good':'')}><i/>{practice?'模拟模式':online?(s?.data.ros.online?'真机在线':'等待反馈'):connecting?'连接中':'未连接'}</span>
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
        <Controls key={link} status={s} demo={practice} dir={dir} speed={speed} canEnable={canEnable} busy={busy||motionBusy(s)}
          side={side} onSide={selectSide} distance={distance} onDistance={setDistance}
          onSpeed={v=>{rate.current=v;setSpeed(v)}} onPress={press} onRelease={release} onEnable={()=>practice?enable():setDialog('arm')}
          stop={()=>stop()} onStep={step} tool={tool} onTool={selectTool}/>
      </div>
      {page===1&&<Diagnostics s={s} demo={practice}/>}
      {page===2&&<Logs entries={entries}/>}
    </main>
    <footer><Terminal/><button className={'recent '+entries[0]?.level} onClick={reviewLatest}
      title={enabled?'在操控台查看最近一条消息':'查看操作记录'}><time>{entries[0]?.time}</time><span>{entries[0]?.message}</span><ChevronRight/></button>
      <span className="push">ROS 2 Humble</span><i/>SDK {s?.sdk||'—'}<i/>R1 Console v{version}
    </footer>
    {(cause||brakeWarning||toast)&&<div role="alert" className={'toast'+(cause||brakeWarning?' control-notice':'')}>
      <div>{(cause||brakeWarning)&&<strong>{!online?'SSH 未连接或已断开':enabled?'SSH 在线 · 保持使能':
        awaitingReadOnly.current?'SSH 会话保留 · 等待停控确认':'SSH 在线 · 当前只读'}</strong>}
        {cause||(!brakeWarning&&toast)}{brakeWarning&&<strong>{brakeWarning}</strong>}</div>
      <button className="icon-btn" onClick={clearNotice} aria-label="关闭通知"><X/></button></div>}
    {dialog==='login'&&<ConnectDialog host={host} username={username} close={()=>setDialog(null)} login={login}/>}
    {dialog==='arm'&&<ArmDialog close={()=>setDialog(null)} allowed={canEnable} host={host} confirm={enable}/>}
  </div>
}
createRoot(document.getElementById('root')!).render(<App/>)
