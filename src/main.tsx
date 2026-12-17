import {useCallback,useEffect,useRef,useState} from 'react'
import {createRoot} from 'react-dom/client'
import {Activity, ChevronRight, ClipboardList, Gamepad2, OctagonPause, PlugZap, Power, Unplug, X, Terminal, LoaderCircle} from 'lucide-react'
import {Viewport} from './Viewport'
import {Controls,bindings,type Tool} from './Controls'
import {ArmDialog,ConnectDialog,Device,Diagnostics,Logs} from './Panels'
import {angular,speedLevels,directionNames,simulate,simulated,type Status,type Direction,type Command,type Entry,type Level,type Login} from './protocol'
import {version} from '../package.json'
import './style.css'

const tabs=[['操控台',Gamepad2],['设备诊断',Activity],['操作记录',ClipboardList]] as const
function App(){
  const [page,setPage]=useState(0)
  const [dialog,setDialog]=useState<'login'|'arm'|null>(null)
  const [link,setLink]=useState<'offline'|'connecting'|'online'|'demo'>('offline')
  const [host,setHost]=useState('')
  const [username,setUsername]=useState('')
  const [s,setStatus]=useState<Status|null>(null)
  const [tool,setTool]=useState<Tool>('底盘')
  const [loading,setLoading]=useState(false)
  const [speed,setSpeed]=useState(.03)
  const [dir,setDir]=useState<Direction>('stop')
  const [busy,setBusy]=useState(false)
  const [pending,setPending]=useState(false)
  const [entries,setEntries]=useState<Entry[]>([])
  const [toast,setToast]=useState('')
  const latest=useRef<Status|null>(null), demo=useRef(false), armed=useRef(false), requested=useRef(false)
  const held=useRef({id:'',dir:'stop' as Direction})
  const rate=useRef(.03)
  const lastUpdate=useRef(0),busyTimer=useRef(0),pendingTimer=useRef(0)
  const online=link==='online', practice=link==='demo', connecting=link==='connecting'
  const enabled=!!s?.enabled
  const canEnable=!!s&&!enabled&&!pending&&!s.reason&&!loading
  const log=useCallback((message:string,level:Level='info')=>{
    const entry={message:(demo.current?'[模拟] ':'')+message,time:new Date().toLocaleTimeString('zh-CN',{hour12:false}),level}
    setEntries(items=>[entry,...items].slice(0,300))
    if(level!=='info')setToast(message)
  },[])
  const report=useCallback((txt:string)=>log(txt,'error'),[log])
  const accept=useCallback((status:Status|null)=>{
    lastUpdate.current=performance.now()
    latest.current=status
    if(status?.enabled && !requested.current && !armed.current){
      if(!demo.current)window.robot?.command({op:'stop'})
      return
    }
    if(status?.enabled && !armed.current){
      log('本机已使能，请保持对机器人及周边的观察')
      setPending(false)
      clearTimeout(pendingTimer.current)
    }
    armed.current=!!status?.enabled
    if(!status?.enabled){
      held.current={id:'',dir:'stop'}
      setDir('stop')
      setBusy(false)
    }
    setStatus(status)
  },[log])
  const send=useCallback((c:Command)=>{
    if(demo.current){
      if(latest.current)accept(simulate(latest.current,c))
    }else if(c.op==='stop'||(latest.current&&performance.now()-lastUpdate.current<380)){
      window.robot?.command({...c,stamp:latest.current?.stamp})
    }
  },[accept])
  const stop=useCallback(()=>{
    held.current={id:'',dir:'stop'}
    setDir('stop')
    const active=armed.current||requested.current
    requested.current=false
    armed.current=false
    setPending(false)
    clearTimeout(pendingTimer.current)
    if(active){
      send({op:'stop'})
      log('已请求停止并释放本机控制')
    }
  },[log,send])
  const go=useCallback((next:number)=>{
    if(next!==0)stop()
    setPage(next)
  },[stop])
  const pulse=useCallback(()=>{
    if(!armed.current||!requested.current)return
    send({op:'pulse',speed:rate.current,dir:held.current.dir})
  },[send])
  const press=useCallback((d:Direction,id:string)=>{
    if(!armed.current||!requested.current||held.current.id||busy||s?.data.arm_jog.active||page!==0||tool!=='底盘'||dialog)return
    held.current={id,dir:d}
    setDir(d)
    pulse()
    log(directionNames[d]+' · '+(d.startsWith('turn')?angular[speedLevels.indexOf(rate.current)]+' rad/s':rate.current+' m/s'))
  },[busy,dialog,page,pulse,tool,log,s?.data.arm_jog.active])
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
        accept(null);setLink('offline');setPending(false);requested.current=false;setDialog(null)
        log(msg.reason||'已断开连接',msg.reason?'error':'info')
      }else if(msg.type==='status'){
        if(!latest.current)log('SSH 已就绪，正在订阅 ROS 2 反馈')
        if(!latest.current?.data.ros.online && msg.data.ros.online)log('已收到本体反馈，当前为只读模式')
        setLink('online')
        accept(msg)
      }else{
        if(msg.level==='error'){setPending(false);stop()}
        log(msg.message,msg.level)
      }
    })
    const hidden=()=>{if(document.hidden)stop()}
    window.addEventListener('blur',stop)
    document.addEventListener('visibilitychange',hidden)
    window.addEventListener('pagehide',stop)
    const timer=setInterval(()=>{
      if(!demo.current&&latest.current&&performance.now()-lastUpdate.current>550){
        stop()
        window.robot?.disconnect()
        accept(null)
        log('反馈已中断，正在关闭会话，请现场确认停车','error')
      }else if(armed.current)pulse()
    },80)
    return ()=>{
      clearInterval(timer);remove?.()
      window.removeEventListener('blur',stop)
      document.removeEventListener('visibilitychange',hidden)
      window.removeEventListener('pagehide',stop)
    }
  },[accept,pulse,stop,log,report])
  useEffect(()=>{
    function keydown(e:KeyboardEvent){
      if(e.key==='Escape'){stop();return}
      if(dialog||e.repeat||e.altKey||e.ctrlKey||e.metaKey||e.shiftKey)return
      const key=e.key.toLowerCase()
      if(Object.hasOwn(bindings,key))press(bindings[key],key)
    }
    const keyup=(e:KeyboardEvent)=>release(e.key.toLowerCase())
    window.addEventListener('keydown',keydown);window.addEventListener('keyup',keyup)
    return ()=>{window.removeEventListener('keydown',keydown);window.removeEventListener('keyup',keyup)}
  },[press,release,dialog,stop])
  useEffect(()=>{
    if(!toast)return
    const t=setTimeout(()=>setToast(''),5500)
    return ()=>clearTimeout(t)
  },[toast])
  function login(opts:Login){
    setDialog(null)
    if(!window.robot){report('请在 R1 Console 桌面应用中连接真机');return}
    setHost(opts.host);setUsername(opts.username);setLink('connecting')
    setToast('')
    log('正在通过 SSH 连接 '+opts.host)
    window.robot.connect(opts)
  }
  function startDemo(){
    if(link!=='offline')return
    demo.current=true
    setLink('demo');setToast('')
    accept(simulated())
    log('已进入本地练习，所有操作仅影响模拟数据')
  }
  function disconnect(){
    stop()
    if(demo.current){
      accept(null)
      log('退出本地模拟')
      demo.current=false
      setLink('offline')
    }else window.robot?.disconnect()
    rate.current=.03;setSpeed(.03);setTool('底盘')
  }
  function enable(){
    if(!canEnable||page!==0)return
    setDialog(null)
    setPending(true);requested.current=true
    pendingTimer.current=window.setTimeout(()=>{if(!armed.current&&requested.current){stop();log('使能未获确认，已取消请求','warn')}},1800)
    log('申请控制权')
    send({op:'arm'})
  }
  function step(c:Command){
    if(!armed.current||busy||held.current.id||(c.op!=='jog'&&c.op!=='grip'))return
    setBusy(true)
    clearTimeout(busyTimer.current)
    busyTimer.current=window.setTimeout(()=>setBusy(false),c.op==='grip'?1750:700)
    send(c)
    log((c.arm==='left'?'左':'右')+(c.op==='grip'?'夹爪开度':'臂 J'+c.joint)+' 请求 '+(c.delta>0?'+':'')+c.delta+(c.op==='grip'?'%':'°'))
  }
  return <div className="shell">
    <header>
      <div className="brand"><svg viewBox="0 0 36 36" fill="none"><rect width="36" height="36" rx="10" fill="#2465ed"/><path d="M9 26V10h12a5 5 0 0 1 0 10H9m10 0 7 6" stroke="white" strokeWidth="3.2" strokeLinejoin="round" strokeLinecap="round"/></svg>R1 Console</div>
      <nav>{tabs.map(([label,Icon],i)=><button key={label} className={i===page?'active':''} onClick={()=>go(i)}><Icon/>{label}</button>)}</nav>
      <div className="connection">
        <span className={'indicator '+(practice?'warning':online?'good':'')}><i/>{practice?'模拟模式':online?(s?.data.ros.online?'真机在线':'等待反馈'):connecting?'连接中':'未连接'}</span>
        {link==='offline'?<button className="btn primary" onClick={()=>setDialog('login')}><PlugZap/>连接机器人</button>:
          <button className="btn" onClick={disconnect}>{connecting?<LoaderCircle className="spin"/>:practice?<Unplug/>:<Power/>}{practice?'退出模拟':connecting?'取消连接':'断开连接'}</button>}
        <button title="仅停止本机控制，紧急情况请使用物理急停" disabled={!enabled&&!pending} className="btn danger" onClick={stop}><OctagonPause/>停止控制<kbd>Esc</kbd></button>
      </div>
    </header>
    {practice&&<div className="demo-banner">模拟练习 · 仅演示操作与数值变化，不连接真机</div>}
    <main>
      <div hidden={page!==0} className="workspace">
        <Device s={s} host={host} demo={practice} connect={()=>setDialog('login')} simulate={startDemo} diagnose={()=>go(1)}/>
        <Viewport status={s} online={online} visible={page===0} report={report} onBusy={setLoading}/>
        <Controls status={s} demo={practice} dir={dir} speed={speed} canEnable={canEnable} busy={busy||!!s?.data.arm_jog.active}
          onSpeed={v=>{rate.current=v;setSpeed(v)}} onPress={press} onRelease={release} onEnable={()=>practice?enable():setDialog('arm')}
          stop={stop} onStep={step} tool={tool} onTool={setTool}/>
      </div>
      {page===1&&<Diagnostics s={s} demo={practice}/>}
      {page===2&&<Logs entries={entries}/>}
    </main>
    <footer><Terminal/><button className={'recent '+entries[0]?.level} onClick={()=>go(2)}><time>{entries[0]?.time}</time><span>{entries[0]?.message}</span><ChevronRight/></button>
      <span className="push">ROS 2 Humble</span><i/>SDK {s?.sdk||'—'}<i/>R1 Console v{version}
    </footer>
    {toast&&<div role="alert" className="toast">{toast}<button className="icon-btn" onClick={()=>setToast('')} aria-label="关闭通知"><X/></button></div>}
    {dialog==='login'&&<ConnectDialog host={host} username={username} close={()=>setDialog(null)} login={login}/>}
    {dialog==='arm'&&<ArmDialog close={()=>setDialog(null)} allowed={canEnable} host={host} confirm={enable}/>}
  </div>
}
createRoot(document.getElementById('root')!).render(<App/>)
