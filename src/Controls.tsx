import {useState} from 'react'
import {ArrowDown,ArrowLeft,ArrowRight,ArrowUp,RotateCcw,RotateCw,LockKeyhole,UnlockKeyhole,Square,SlidersHorizontal,Minus,Plus,Keyboard,ChevronsLeftRight,ChevronsRightLeft} from 'lucide-react'
import {angular,chassisStationary,degrees,directionNames,eeSpeedLevels,fmt,fresh,maxEeStepMm,speedLevels,validEeStep,withinLimits,precisionReady,type Direction,type Command,type EeSpeed,type Side,type Status,type Axis,type PausePhase} from './protocol'

const pad=[
  ['q','turn_left', RotateCcw],['w','forward',ArrowUp],['e','turn_right',RotateCw],
  ['a','left',ArrowLeft],['','stop',Square],['d','right',ArrowRight],
  ['s','back',ArrowDown]
] as const
export const bindings = Object.fromEntries(pad.filter(row=>row[0]).map(([key,dir])=>[key,dir])) as Record<string,Direction>
export type Tool='底盘'|'机械臂'|'末端'|'夹爪'
type Props={
  status:Status|null,demo:boolean,dir:Direction,speed:number,canEnable:boolean,busy:boolean,pausePhase:PausePhase|null,
  onSpeed:(s:number)=>void,onPress:(d:Direction,id:string)=>void,onRelease:(id:string)=>void,onEnable:()=>void,
  stop:()=>void,onStep:(cmd:Command)=>void,tool:Tool,onTool:(t:Tool)=>void,
  side:Side,onSide:(s:Side)=>void,distance:boolean,onDistance:(v:boolean)=>void
}
function Choice({values,step,onChange,unit,disabled}:{values:number[],step:number,onChange:(v:number)=>void,unit:string,disabled:boolean}){
  return <div className="choices">{values.map(v=><button key={v} disabled={disabled} className={step===v?'selected':''} onClick={()=>onChange(v)}>{v}{unit}</button>)}</div>
}
function SpeedChoices<T extends number>({label,levels,value,onChange,disabled}:{
  label:string,levels:readonly T[],value:T,onChange:(v:T)=>void,disabled:boolean
}){
  return <div className="choices" role="group" aria-label={label}>{levels.map((v,k)=>
    <button key={v} disabled={disabled} aria-pressed={value===v} className={value===v?'selected':''}
      onClick={()=>onChange(v)}>{['低速','中速','高速'][k]}</button>)}</div>
}
function Millimetres({label,value,change,min,max,disabled}:{
  label:string,value:string,change:(v:string)=>void,min:number,max:number,disabled:boolean
}){
  const valid=Number.isInteger(+value)&&+value>=min&&+value<=max
  return <label className="mm-input">{label}<span className="muted">{min}–{max} mm</span>
    <input type="number" min={min} max={max} step={1} value={value} disabled={disabled} aria-invalid={!valid}
      aria-label={label+'（毫米）'} onChange={e=>change(e.currentTarget.value)}/>
  </label>
}
function MotionProgress({s,tool,distance,side}:Pick<Props,'tool'|'distance'|'side'> & {s:Status|null}){
  if(!s?.enabled)return null
  const {step,arm_jog:jog,ee_step:ee}=s.data
  const current=tool==='底盘'&&distance?step:tool==='机械臂'&&side===jog.arm?jog:
    tool==='末端'&&side===ee.arm?ee:null
  if(!current||current.status==='idle')return null
  const eeLabel=`${ee.arm==='left'?'左':'右'}臂末端 ${ee.axis?.toUpperCase()}`
  if(current===ee&&ee.status==='planning')return <div className="motion-progress">
    <span>{eeLabel} · {ee.mm} mm</span><strong>规划中</strong>
  </div>
  const amount=Math.round(current.progress*100)
  const result=current.status==='holding'?'等待停稳':current.status==='incomplete'?(current===step?'距离偏差':'未到位'):
    current.active?amount+'%':current===ee?'轴向到位':'已完成'
  const jointTravel=jog.traveled_deg==null?'':fmt(jog.traveled_deg,2)+'° / '
  const label=current===step?`${directionNames[step.dir!]} · 估算 ${fmt(step.traveled_mm)} / ${step.mm} mm`:
    current===jog?`${jog.arm==='left'?'左':'右'}臂 J${jog.joint} · ${jointTravel}${jog.delta_deg}°`:
    `${eeLabel} · ${fmt(ee.displacement_mm,2)} / ${ee.mm} mm`
  return <div className="motion-progress">
    <span>{label}</span><strong>{result}</strong>
    {current===ee&&ee.lateral_mm!=null&&<span className="offset-reading">侧偏 {fmt(ee.lateral_mm,2)} mm</span>}
    {current.active&&<progress aria-label="动作进度" value={amount} max="100"/>}
  </div>
}
const axes = [['x','前','后'],['y','左','右'],['z','上','下']] as const
function EndEffector({s,side,canMove,onStep,disabled,waitingReference,speed,onSpeed}:{
  s:Status|null,side:Side,canMove:boolean,onStep:Props['onStep'],disabled:boolean,waitingReference:boolean
  speed:EeSpeed,onSpeed:(v:EeSpeed)=>void
}){
  const [input,setInput]=useState('5')
  const key=`ee_${side}` as const
  const measured=fresh(s,key)?s?.data.feedback[key]:null
  const supported=measured?.frame==='base_link'
  const reason=s?.data.ee_step.reason || (s&&!supported?'等待底盘坐标系下的末端反馈':
    waitingReference?'等待关节保持目标与反馈稳定。':'')
  const mm=Number(input)
  const valid=mm>0&&validEeStep(mm)
  function move(axis:Axis,sign:number){
    if(canMove&&supported&&valid&&!reason)onStep({op:'ee',axis,arm:side,mm:sign*mm,speed_mm_s:speed})
  }
  return <div className="end-effector">
    <div className="small-heading">末端坐标<span className="muted">底盘坐标系 · mm</span></div>
    <div className="xyz">{axes.map(([axis],i)=><div key={axis}>
      <span>{axis.toUpperCase()}</span>{supported?fmt(measured.pos[i]*1000):'—'}</div>)}</div>
    <Millimetres label="位移步长" min={1} max={maxEeStepMm} value={input} change={setInput} disabled={disabled}/>
    <div className="ee-speed">
      <div className="small-heading">末端峰值速度<span className="number">{speed} mm/s</span></div>
      <SpeedChoices label="末端速度" levels={eeSpeedLevels} value={speed} onChange={onSpeed} disabled={disabled}/>
    </div>
    <div className="axis-buttons" key={disabled?'locked':'ready'}>{axes.map(([axis,positive,negative])=>
      <div key={axis}>
        <button disabled={!canMove||!valid||!supported||!!reason} onClick={()=>move(axis,-1)}><Minus/>{negative}</button>
        <strong>{axis.toUpperCase()}</strong>
        <button disabled={!canMove||!valid||!supported||!!reason} onClick={()=>move(axis,1)}><Plus/>{positive}</button>
      </div>)}</div>
    <p className={reason?'caution':'muted'}>{reason||(!valid?`请输入 1–${maxEeStepMm} 之间的整数。`:s?.data.dry_run?'模拟模式仅演示坐标变化。':'按当前朝向规划，请留意整条手臂。侧偏和进度偏差仅提醒，未到位不自动补走。')}</p>
  </div>
}

export function Controls(p:Props) {
  const {status:s,tool,side,distance}=p
  const [joint,setJoint]=useState(1)
  const [step,setStep]=useState(1)
  const [grip,setGrip]=useState(5)
  const [eeSpeed,setEeSpeed]=useState<EeSpeed>(eeSpeedLevels[0])
  const [input,setInput]=useState('50')
  const mm=Number(input)
  const valid=Number.isInteger(mm)&&mm>=10&&mm<=300
  const enabled=!!s?.enabled
  const locked=p.dir!=='stop'||p.busy
  // Replace the action buttons across a pause. Otherwise a mouse-up after
  // recovery can activate a button originally pressed before the pause.
  const actionKey=p.pausePhase?'paused':'ready'
  const precision=tool==='机械臂'?'jog':tool==='末端'?'ee':tool==='夹爪'?'grip':distance?'step':null
  const blocked=!!s&&!!precision&&!precisionReady(s,precision,side)
  const waitingReference=precision==='ee'&&!locked&&!!s&&!s.data.dry_run&&s.data.ee_step.reference_ready?.[side]!==true
  const canMove=enabled&&!p.busy&&!blocked
  const arm=fresh(s,'arm_'+side)?s?.data.feedback[`arm_${side}`].pos:null
  const gripPos=fresh(s,'gripper_'+side)?s?.data.feedback[`gripper_${side}`].pos:null
  const i=speedLevels.indexOf(p.speed)
  const brakeRequested=enabled&&s?.data.state.brake_requested
  const hint=!s?'连接机器人或进入模拟练习后可使能。':
    p.pausePhase==='requested'?'已请求暂停，等待机器人确认。请现场检查是否停稳。':
    p.pausePhase==='confirmed'?'控制权保留，等待停稳和通信恢复。':s.reason||
    (s.data.ee_step.status==='planning'?'正在规划并复核轨迹，按 Esc 可停止控制。':
     p.busy?'执行中，按 Esc 可中止并释放控制。':
     blocked&&fresh(s,'chassis')&&!chassisStationary(s)?'请等待底盘停稳再执行单步。':
     blocked&&!waitingReference?'等待有效的步进反馈，请检查设备诊断。':
     !enabled?'使能将释放底盘刹车，请先确认周围安全。':
     brakeRequested?'已请求制动，下次底盘运动将松闸。':p.demo?'按 Esc 或切出窗口将停止模拟控制。':'切出窗口将暂停运动，按 Esc 停止并释放控制。')
  return <section className="panel controls side-panel">
    <h2><SlidersHorizontal/>运动控制<span className={'badge push '+(enabled?'amber':'')}>{enabled&&!p.pausePhase?<UnlockKeyhole/>:<LockKeyhole/>}{p.pausePhase==='requested'?'暂停中':p.pausePhase?'已暂停':enabled?'已使能':'只读'}</span></h2>
    <div className="switcher">{(['底盘','机械臂','末端','夹爪'] as Tool[]).map(t=><button className={tool===t?'selected':''} key={t} disabled={locked} onClick={()=>p.onTool(t)}>{t}</button>)}</div>
    {tool==='底盘'? <div className={'drive'+(distance?' distance':'')}>
      <div className="drive-mode">{['按住移动','距离步进'].map((v,k)=>
        <button key={v} disabled={locked} aria-pressed={distance===!!k} onClick={()=>p.onDistance(!!k)}>{v}</button>)}</div>
      <div className="small-heading">移动速度<span className="number">{fmt(p.speed,2)} m/s</span></div>
      <SpeedChoices label="底盘速度" levels={speedLevels} value={p.speed} onChange={p.onSpeed} disabled={locked}/>
      {distance?<Millimetres label="目标距离" value={input} change={setInput} min={10} max={300} disabled={locked}/>:
        <div className="muted rotation">转动速度 <span>{fmt(angular[i],2)} rad/s</span></div>}
      <div className="pad" key={actionKey}>
        {pad.map(([k,d,Icon])=>{
          const halt=d==='stop'
          if(distance&&(d==='turn_left'||d==='turn_right'))return null
          return <button key={d} title={directionNames[d]} aria-label={directionNames[d]}
            disabled={halt?!enabled:!canMove||(distance&&!valid)}
            className={[(halt?'halt':!p.pausePhase&&(p.dir===d||s?.data.step.status==='running'&&s.data.step.dir===d)?'pushed':''),d].join(' ')}
            onPointerDown={e=>{
              if(e.button!==0||!e.isPrimary)return
              if(halt){p.stop();return}
              if(distance)return
              e.currentTarget.setPointerCapture(e.pointerId)
              p.onPress(d,'p'+e.pointerId)
            }}
            onLostPointerCapture={e=>p.onRelease('p'+e.pointerId)}
            onPointerUp={e=>p.onRelease('p'+e.pointerId)}
            onPointerCancel={e=>p.onRelease('p'+e.pointerId)}
            onContextMenu={e=>e.preventDefault()}
            onClick={e=>{
              if(halt&&e.detail===0)p.stop()
              if(distance&&valid&&canMove&&d!=='stop'&&d!=='turn_left'&&d!=='turn_right')
                p.onStep({op:'step',dir:d,mm,speed:p.speed})
            }}>
            {k&&!distance&&<kbd>{k.toUpperCase()}</kbd>}<Icon size={halt?18:23} fill={halt?'currentColor':'none'}/>{directionNames[d]}</button>
        })}
      </div>
      <div className="muted usage">{distance?(valid?'单击走一步 · 按速度反馈估算距离':'请输入 10–300 之间的整数。'):<><Keyboard/>按住移动，松开停止</>}</div>
    </div>:<>
      <div className="choices">{(['left','right'] as Side[]).map(key=><button key={key} disabled={locked} className={side===key?'selected':''} onClick={()=>p.onSide(key)}>{key==='left'?'左':'右'}{tool==='夹爪'?'夹爪':'臂'}</button>)}</div>
      {tool==='末端'?<EndEffector s={s} side={side} canMove={canMove} onStep={p.onStep} disabled={locked}
        waitingReference={waitingReference} speed={eeSpeed} onSpeed={setEeSpeed}/>:
      tool==='机械臂'? <div className="joints">
        <div className="small-heading">选择关节<span className="muted">当前角度</span></div>
        <div className="joint-grid">{Array.from({length:7},(_,j)=><button key={j} disabled={locked} className={joint===j+1?'selected':''} onClick={()=>setJoint(j+1)}>J{j+1} <strong>{arm?fmt(degrees(arm[j]))+'°':'—'}</strong></button>)}</div>
        <div className="small-heading">单次步进</div>
        <Choice values={[1,2,5]} step={step} unit="°" onChange={setStep} disabled={locked}/>
        <div className="step" key={actionKey}>{[-1,1].map(d=><button key={d} disabled={!canMove||!withinLimits(s,side,joint,d*step)}
          aria-label={`${side==='left'?'左':'右'}臂 J${joint} ${d<0?'减小':'增加'} ${step}°`}
          title={arm&&!withinLimits(s,side,joint,d*step)?'目标超出关节限位或限位缺失':undefined}
          onClick={()=>p.onStep({op:'jog',arm:side,joint,delta:d*step})}>{d<0?<Minus/>:<Plus/>} J{joint} · {step}°</button>)}</div>
      </div>:<div className="gripper">
        <div className="small-heading">当前开度<span className="number">{fmt(gripPos)} %</span></div>
        <div className="grip-diagram"><i style={{transform:'translateX(-'+(gripPos??0)*0.44+'px)'}}/><i style={{transform:'translateX('+(gripPos??0)*0.44+'px)'}}/></div>
        <div className="small-heading">开度增量</div>
        <Choice values={[2,5,10]} step={grip} unit="%" onChange={setGrip} disabled={locked}/>
        <div className="step" key={actionKey}>{[-1,1].map(d=><button key={d} disabled={!canMove||gripPos==null||(d<0?gripPos<.2:gripPos>99.8)} onClick={()=>p.onStep({op:'grip',arm:side,delta:d*grip})}>{d<0?<><ChevronsRightLeft/>闭合</>:<><ChevronsLeftRight/>张开</>} {grip}%</button>)}</div>
      </div>}
      {tool!=='末端'&&<div className="muted usage">{tool==='机械臂'?'单击执行一步 · 平滑加减速':'单击执行一步，请留意夹伤风险'}</div>}
    </>}
    <div className="enable-zone">
      {!p.pausePhase&&<MotionProgress s={s} tool={tool} distance={distance} side={side}/>}
      <p className={s?.reason||brakeRequested||p.pausePhase?'caution':''}>{hint}</p>
      {enabled?<button className="btn danger-light" onClick={p.stop}><LockKeyhole/>停止并释放控制</button>:
        <button className="btn primary" disabled={!p.canEnable} onClick={p.onEnable}><UnlockKeyhole/>{p.demo?'使能模拟控制':'申请控制并使能'}</button>}
    </div>
  </section>
}
