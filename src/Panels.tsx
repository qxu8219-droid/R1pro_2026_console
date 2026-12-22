import {Activity, BatteryFull, Box, Bot, Cable, CheckCircle2, ChevronRight, CircleAlert, Cpu, FileDown, Gauge, Lock, MonitorPlay, Move3d, Radio, Rotate3D, ShieldCheck, SlidersHorizontal, Wifi, X} from 'lucide-react'
import {useEffect, useRef, useState, type ReactNode} from 'react'
import {JointFeedback} from './JointFeedback'
import {feedbackNames,fmt,fresh,type Status,type Entry,type Login,type LoginDefaults,type Group} from './protocol'

export function Device({s,host,demo,simulate,diagnose,group,selectGroup,showJoints,onShowJoints}:{
  s:Status|null,host:string,demo:boolean,simulate?:()=>void,diagnose:()=>void,
  group:Group,selectGroup:(g:Group)=>void,showJoints:boolean,onShowJoints:(v:boolean)=>void
}){
  const b=s?.data.feedback.bms
  // Indicators show whether each signal has been received. They do not affect control.
  const has=(key:string)=>!!s?.data.feedback[key as keyof typeof s.data.feedback]
  const systems=[
    ['移动底盘',Gauge,has('chassis')&&has('faults')&&!s?.data.feedback.faults.active.length],
    ['躯干',Move3d,!!s?.torso],
    ['左机械臂',Rotate3D,has('arm_left')],['右机械臂',Rotate3D,has('arm_right')],
    ['左夹爪',SlidersHorizontal,has('gripper_left')],['右夹爪',SlidersHorizontal,has('gripper_right')]
  ] as const
  return <aside className="device">
    <section className="panel side-panel device-info">
      <h2><Bot/>当前设备</h2>
      <strong className="robot-name">R1 Pro <span>2026</span></strong>
      <div className="address"><Cable size={15}/>{demo?'本地模拟器':host||'未配置机器人'}</div>
      <div className="split-line"></div>
      <div className="battery"><BatteryFull/>电池电量<strong>{fmt(b?.soc,0)}<small> %</small></strong></div>
      <div className={'battery-fill '+(b&&b.soc<30?'low':'')}><i style={{width:Math.max(0,Math.min(b?.soc??0,100))+'%'}}/></div>
      <div className="electrical"><span>电压 <b>{fmt(b?.voltage)} V</b></span><span>电流 <b>{fmt(b?.current)} A</b></span></div>
    </section>
    <section className="panel side-panel systems">
      <h2 className="feedback-heading"><Activity/>
        <button aria-pressed={showJoints} onClick={()=>onShowJoints(true)}>关节反馈</button>
        <button aria-pressed={!showJoints} onClick={()=>onShowJoints(false)}>本体状态</button>
      </h2>
      {showJoints?<JointFeedback s={s} group={group} select={selectGroup}/>:<div className="system-list">{systems.map(([label,Icon,healthy])=><div key={label}><Icon/>{label}
        <span className={'push indicator '+(s?(healthy?'good':'warning'):'')}><i/>{s?(healthy?'在线':'异常'):'离线'}</span>
      </div>)}</div>}
      <div className="split-line"></div>
      <div className="system-end"><Radio/>遥控器<strong className="push">{s?.mode==null?'—':s.mode===5?'上位机 · 5':'模式 '+s.mode}</strong></div>
    </section>
    {s?<button className="panel alt-action" onClick={diagnose}><Cpu/>查看设备诊断<ChevronRight className="push"/></button>:
      <button className="panel alt-action" disabled={!simulate} onClick={simulate}><MonitorPlay/>模拟练习<ChevronRight className="push"/></button>}
  </aside>
}

export function Diagnostics({s,demo}:{s:Status|null,demo:boolean}){
  const control=s?.enabled?'本机已使能':'只读'
  const feedback=s?.data.feedback
  const info=[['数据来源',!s?'未连接':demo?'本地模拟':'真机 · SSH'],['星海图 SDK',s?.sdk||'—'],['ROS 2',s?(s.data.ros.online?'在线':'离线'):'—'],['遥控器模式',s?.mode??'—'],['HDAS 诊断',s?.hdas==null?'无反馈':s.hdas===0?'正常':'异常 · '+s.hdas],['底盘故障',feedback?.faults?feedback.faults.active.length+' 项':'—'],['控制权限',control]]
  return <div className="diagnostics">
    <section className="panel side-panel"><h2><ShieldCheck/>控制状态</h2>
      <div className="diagnostic-note">{!s?'连接机器人后开始显示反馈。':s.enabled?'按 Esc 停止并释放控制。机器人安全由现场人员和外部保护平台负责。':'反馈仅用于显示，不参与控制校验。'}</div>
      {info.map(([name,val])=><div className="detail" key={name}>{name}<b>{val}</b></div>)}
      <p className="muted">控制权仅在桌面端之间互斥。请先退出其他遥操作或导航任务。</p>
    </section>
    <section className="panel side-panel"><h2><Wifi/>反馈时效</h2>
      <table><thead><tr><th>信号</th><th>距上次反馈</th><th>状态</th></tr></thead><tbody>{Object.entries(feedbackNames).map(([k,label])=>{
        const age=s?.data.ros.feedback_age_s[k]
        return <tr key={k}><td>{label}</td><td>{age==null?'—':Math.round(age*1000)+' ms'}</td><td className={fresh(s,k)?'good':''}>{s?fresh(s,k)?'正常':'延迟':'—'}</td></tr>
      })}</tbody></table><p className="muted">仅作显示，不参与控制。按机器人本机时钟计算。</p>
    </section>
    <section className="panel side-panel"><h2><Box/>关节角度</h2>
      <table><thead><tr><th>关节</th><th>左臂</th><th>右臂</th><th>躯干</th></tr></thead>
      <tbody>{Array.from({length:7},(_,j)=><tr key={j}><td>J{j+1}</td>{[feedback?.arm_left?.pos,feedback?.arm_right?.pos,s?.torso].map((v,i)=><td key={i}>{v?.[j]!=null?fmt(v[j]*180/Math.PI)+'°':'—'}</td>)}</tr>)}</tbody></table>
      <h3>末端位置 · m</h3>
      {(['left','right'] as const).map(k=><div className="detail" key={k}>{k==='left'?'左臂':'右臂'}<b>{feedback?.[`ee_${k}`]?.pos.map(v=>fmt(v,3)).join(' / ')??'—'}</b></div>)}
    </section>
  </div>
}

export function Logs({entries}:{entries:Entry[]}){
  const [errors,setErrors]=useState(false)
  const visible=entries.filter(e=>!errors||e.level!=='info')
  function save(){
    const url=URL.createObjectURL(new Blob([visible.map(e=>[e.time,e.level,e.message].join(' · ')).join('\n')],{type:'text/plain;charset=utf-8'}))
    const a=document.createElement('a');a.href=url;a.download='r1-console-'+Date.now()+'.txt';a.click()
    setTimeout(()=>URL.revokeObjectURL(url),500)
  }
  return <section className="panel side-panel history"><h2><Activity/>操作记录
    <label className="push"><input type="checkbox" checked={errors} onChange={e=>setErrors(e.target.checked)}/>仅看提醒与异常</label>
    <button className="btn" onClick={save} disabled={!visible.length}><FileDown/>导出</button></h2>
    <p className="muted">仅在本次应用运行期间保留最近 300 条事件。操作记录显示请求和状态变化，动作结果请结合反馈确认。</p>
    {visible.map((entry,i)=><div key={i} className={'log-row '+entry.level}><time>{entry.time}</time>{entry.level==='info'?<CheckCircle2/>:<CircleAlert/>}<span>{entry.message}</span></div>)}
    {!visible.length&&<div className="no-events">暂无符合条件的事件</div>}
  </section>
}

function Modal({title,close,children}:{title:string,close:()=>void,children:ReactNode}){
  const modal=useRef<HTMLDialogElement>(null)
  useEffect(()=>{const el=modal.current;el?.showModal();return ()=>el?.close()},[])
  return <dialog ref={modal} onCancel={close} aria-label={title}>
    <h2>{title}<button className="icon-btn push" aria-label="关闭" onClick={close}><X/></button></h2>
    {children}
  </dialog>
}
export function ConnectDialog({defaults,close,login}:{defaults:LoginDefaults,close:()=>void,login:(v:Login)=>void}){
  const {host,username,bound,remember,error}=defaults
  const firstField=useRef<HTMLInputElement>(null)
  useEffect(()=>{firstField.current?.focus()},[])
  return <Modal title="连接机器人" close={close}>
    <form autoComplete="off" onSubmit={e=>{
      e.preventDefault()
      if(error)return
      const fields=new FormData(e.currentTarget)
      login({host:String(fields.get('host')).trim(),username:String(fields.get('username')).trim(),
        password:String(fields.get('password')),remember:fields.has('remember')})
      e.currentTarget.reset()
    }}>
      {error?<p className="connection-hint caution" role="alert">{error}</p>:
        <div className="connection-hint"><Lock/>SSH 端口 22 · 密码仅用于本次登录</div>}
      <fieldset disabled={!!error}>
        <label>机器人 IPv4 地址<input required name="host" defaultValue={host} ref={host?null:firstField} placeholder="192.0.2.10"/></label>
        <label>SSH 用户名<input required name="username" defaultValue={username} spellCheck={false}/></label>
        <label>SSH 密码<input required ref={host?firstField:null} name="password" type="password" autoComplete="off"/></label>
        <div className="check">
          <input type="checkbox" id="remember" name="remember" defaultChecked={remember} aria-describedby="remember-hint"/>
          <label htmlFor="remember">记住 IP 地址和用户名</label><small id="remember-hint">登录成功后生效</small>
        </div>
        {!error&&<p className="muted">{bound?'更改 IP 地址后仍会核对已绑定的主机指纹。':'首次连接时，请通过机器人本机或管理员核对完整的 Ed25519 指纹。确认匹配后才会发送密码。'}</p>}
        <button className="btn primary" type="submit">连接真机</button>
      </fieldset>
    </form>
  </Modal>
}
