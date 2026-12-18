import {useCallback,useEffect,useLayoutEffect,useMemo,useRef,useState} from 'react'
import {createRoot} from 'react-dom/client'
import {Crosshair, Activity, ChevronRight, ClipboardList, Gamepad2, OctagonPause, PlugZap, Power, Unplug, X, Terminal, LoaderCircle} from 'lucide-react'
import {Vision} from './Vision'
import {Viewport} from './Viewport'
import {Controls,bindings,type Tool} from './Controls'
import {ConnectDialog,Device,Diagnostics,Logs} from './Panels'
import {angular,speedLevels,directionNames,simulate,simulated,motionBusy,type Reading,type Snapshot,type Group,type Side,type Status,type Direction,type Command,type Entry,type Level,type Login} from './protocol'
import {version} from '../package.json'
import './style.css'
import './motion.css'

const tabs=[['操控台',Gamepad2],['视觉测量',Crosshair],['设备诊断',Activity],['操作记录',ClipboardList]] as const
type Alert = {toast?:string, cause?:string}
function App(){
  const [page,setPage]=useState(0)
  const vision=page===1
  const [reading,setReading]=useState<Reading>()
  const [snapshot,setSnapshot]=useState<Snapshot>()
  const [dialog,setDialog]=useState<'login'|null>(null)
  const [link,setLink]=useState<'offline'|'connecting'|'online'|'demo'>('offline')
  const [host,setHost]=useState('')
  const [username,setUsername]=useState('')
  const [s,setStatus]=useState<Status|null>(null)
  const received=useMemo(()=>performance.now(),[s])
  const [tool,setTool]=useState<Tool>('底盘')
  const [group,setGroup]=useState<Group>('left')
  const [side,setSide]=useState<Side>('left')
  const [showJoints,setShowJoints]=useState(true)
  const [distance,setDistance]=useState(false)
  const [loading,setLoading]=useState(false)
  const [speed,setSpeed]=useState(.03)
  const [dir,setDir]=useState<Direction>('stop')
  const [pending,setPending]=useState(false)
  const [entries,setEntries]=useState<Entry[]>([])
  const [alert,setAlert]=useState<Alert|null>(null)
  const {toast,cause}=alert??{}
  // Robot feedback is display only. Nothing derived from it blocks or ends a command.
  const latest=useRef<Status|null>(null), demo=useRef(false), armed=useRef(false), requested=useRef(false)
  const held=useRef({id:'',dir:'stop' as Direction})
  const keysDown=useRef(new Set<string>())
  const rate=useRef(.03)
  const online=link==='online', practice=link==='demo', connecting=link==='connecting'
  const enabled=!!s?.enabled
  const canEnable=!!s&&!enabled&&!pending&&!loading
  const resetControls=useCallback(()=>{
    rate.current=.03
    setSpeed(.03);setDistance(false);setGroup('left');setSide('left');setTool('底盘');setShowJoints(true)
  },[])
  const log=useCallback((message:string,level:Level='info')=>{
    const entry={message:(demo.current?'[模拟] ':'')+message,time:new Date().toLocaleTimeString('zh-CN',{hour12:false}),level}
    setEntries(items=>[entry,...items].slice(0,300))
    if(level!=='info')setAlert(prev=>prev?.cause?prev:{toast:message})
  },[])
  const report=useCallback((txt:string)=>log(txt,'error'),[log])
  const clearNotice=useCallback(()=>setAlert(null),[])
  const showCause=useCallback((reason:string)=>setAlert(prev=>({toast:prev?.toast,cause:reason})),[])
  useLayoutEffect(()=>{
    if(!alert)return
    // A repeated warning starts a new display period.
    const timer=window.setTimeout(()=>setAlert(current=>current===alert?null:current),5000)
    return ()=>clearTimeout(timer)
  },[alert])
  const cancelInput=useCallback(()=>{
    held.current={id:'',dir:'stop'}
    setDir('stop')
  },[])
  const accept=useCallback((status:Status|null)=>{
    // An out-of-order frame cannot replace a newer reading.
    if(status&&!demo.current&&status.stamp<=(latest.current?.stamp??-1))return
    latest.current=status
    const nowEnabled=!!status?.enabled
    if(!status||nowEnabled){
      setSnapshot(undefined)
      setReading(undefined)
    }
    if(!status){
      // Drop local input without issuing a command on disconnect.
      cancelInput()
      keysDown.current.clear()
    }else if(nowEnabled&&!armed.current){
      if(!requested.current)log('本机已使能，请保持对机器人及周边的观察')
      requested.current=false
      setPending(false)
    }else if(!nowEnabled&&armed.current){
      requested.current=false
      cancelInput()
      log('控制已释放')
    }
    armed.current=nowEnabled
    setStatus(status)
  },[cancelInput,log])
  const send=useCallback((c:Command)=>{
    if(demo.current){
      if(latest.current)accept(simulate(latest.current,c))
    }else window.robot?.command(c)
  },[accept])
  const stop=useCallback((reason='操作员停止',sentByDesktop=false)=>{
    cancelInput()
    const active=armed.current||requested.current
    requested.current=false
    armed.current=false
    setPending(false)
    if(!active)return
    if(!sentByDesktop)send({op:'stop'})
    if(demo.current)return
    showCause(reason)
    log(reason+'，已请求停控并释放本机控制')
  },[cancelInput,log,send,showCause])
  function reviewLatest(){
    if(!enabled)return go(3)
    const message=entries[0]?.message
    if(message)setAlert(prev=>prev?.cause?prev:{toast:message})
  }
  const pulse=useCallback(()=>{
    if(!armed.current)return
    send({op:'pulse',speed:rate.current,dir:held.current.dir})
  },[send])
  const press=useCallback((d:Direction,id:string)=>{
    if(!armed.current||held.current.id||distance||page!==0||tool!=='底盘'||dialog)return
    held.current={id,dir:d}
    setDir(d)
    pulse()
    log(directionNames[d]+' · '+(d.startsWith('turn')?angular[speedLevels.indexOf(rate.current)]+' rad/s':rate.current+' m/s'))
  },[dialog,distance,page,pulse,tool,log])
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
    const remove=window.robot?.listen(msg=>{
      if(demo.current)return
      if(msg.type==='closed'){
        accept(null);resetControls();setLink('offline');setPending(false);requested.current=false;setDialog(null)
        const detail=msg.reason||'已断开连接'
        if(msg.reason)showCause(detail)
        log(detail,msg.reason?'error':'info')
      }else if(msg.type==='status'){
        if(!latest.current)log('SSH 已就绪，正在接收机器人反馈')
        setLink('online')
        accept(msg)
      }else{
        if(msg.code==='native_stop'){
          if(armed.current||requested.current)stop(msg.message,true)
          return
        }
        if(msg.level!=='info'){
          // A refused enable request is answered at once; no confirmation follows.
          requested.current=false
          setPending(false)
          showCause(msg.message)
        }
        log(msg.message,msg.level)
      }
    })
    // A held direction is repeated so the robot keeps receiving it. The local
    // simulator also needs a tick to advance a running action.
    const timer=setInterval(()=>{if(armed.current&&(demo.current||held.current.id))pulse()},80)
    return ()=>{clearInterval(timer);remove?.()}
  },[accept,log,report,resetControls,showCause,stop])
  function go(next:number){setPage(next)}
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
    // Nothing is sent to the robot. It keeps its last command.
    armed.current=false
    requested.current=false
    if(demo.current){
      accept(null)
      log('退出本地模拟')
      demo.current=false
      setLink('offline')
    }else window.robot?.disconnect()
    resetControls()
  }
  function enable(){
    if(!canEnable||page!==0)return
    clearNotice()
    setDialog(null)
    setPending(true);requested.current=true
    log('申请控制权')
    send({op:'arm'})
  }
  function step(c:Command){
    if(!armed.current||motionBusy(latest.current)||held.current.id||page!==0||dialog||
      c.op==='pulse'||c.op==='arm'||c.op==='stop')return
    send(c)
    if(c.op==='step'){
      log(`请求底盘${directionNames[c.dir]} ${c.mm} mm`)
      return
    }
    const name=c.arm==='left'?'左':'右'
    if(c.op==='ee'){
      log(`请求${name}臂末端 ${c.axis.toUpperCase()} ${c.mm>0?'+':''}${c.mm} mm · 峰值 ${c.speed_mm_s} mm/s`)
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
        <span className={'indicator '+(practice||online?'good':'')}><i/>{practice?'模拟模式':online?(s?.data.ros.online?'真机在线':'等待反馈'):connecting?'连接中':'未连接'}</span>
        {link==='offline'?<button className="btn primary" onClick={()=>setDialog('login')}><PlugZap/>连接机器人</button>:
          <button className="btn" onClick={disconnect}>{connecting?<LoaderCircle className="spin"/>:practice?<Unplug/>:<Power/>}{practice?'退出模拟':connecting?'取消连接':'断开连接'}</button>}
        <button title="停止本机控制并请求制动，紧急情况请使用物理急停" disabled={!enabled&&!pending} className="btn danger" onClick={()=>stop()}><OctagonPause/>停止控制<kbd>Esc</kbd></button>
      </div>
    </header>
    {practice&&<div className="demo-banner">模拟练习 · 仅演示操作与数值变化，不连接真机</div>}
    <main>
      <div hidden={page!==0&&!vision} className={'workspace'+(vision?' vision-mode':'')}>
        {(vision||snapshot)&&<Vision visible={vision} frame={snapshot} setFrame={setSnapshot} key={'vision-'+link} status={s} received={received} pending={pending} loadingModel={loading}
          simulate={link==='offline'?startDemo:undefined} onReading={setReading}/>}
        <Device s={s} host={host} demo={practice} simulate={startDemo} diagnose={()=>go(2)}
          group={group} selectGroup={setGroup} showJoints={showJoints} onShowJoints={setShowJoints}/>
        <Viewport vision={vision} reading={reading} snapshot={snapshot} status={s} online={online} pending={pending} visible={page===0} report={report} onBusy={setLoading}/>
        <Controls key={link} status={s} demo={practice} dir={dir} speed={speed} canEnable={canEnable}
          busy={motionBusy(s)} side={side} onSide={selectSide} distance={distance} onDistance={setDistance}
          onSpeed={v=>{rate.current=v;setSpeed(v)}} onPress={press} onRelease={release} onEnable={enable}
          stop={()=>stop()} onStep={step} tool={tool} onTool={selectTool}/>
      </div>
      {page===2&&<Diagnostics s={s} demo={practice}/>}
      {page===3&&<Logs entries={entries}/>}
    </main>
    <footer><Terminal/><button className={'recent '+entries[0]?.level} onClick={reviewLatest}
      title="查看操作记录"><time>{entries[0]?.time}</time><span>{entries[0]?.message}</span><ChevronRight/></button>
      <span className="push">ROS 2 Humble</span><i/>SDK {s?.sdk||'—'}<i/>R1 Console v{version}
    </footer>
    {(cause||toast)&&<div role="alert" className={'toast'+(cause?' control-notice':'')}>
      <div>{cause&&<strong>{!online?'SSH 未连接或已断开':enabled?'SSH 在线 · 保持使能':'SSH 在线 · 当前只读'}</strong>}
        {cause||toast}</div>
      <button className="icon-btn" onClick={clearNotice} aria-label="关闭通知"><X/></button></div>}
    {dialog==='login'&&<ConnectDialog host={host} username={username} close={()=>setDialog(null)} login={login}/>}
  </div>
}
createRoot(document.getElementById('root')!).render(<App/>)
