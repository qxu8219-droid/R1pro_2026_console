import {useState} from 'react'
import {ArrowDown,ArrowLeft,ArrowRight,ArrowUp,RotateCcw,RotateCw,LockKeyhole,UnlockKeyhole,Square,SlidersHorizontal,Minus,Plus,Keyboard,ChevronsLeftRight,ChevronsRightLeft} from 'lucide-react'
import {angular,directionNames,fmt,fresh,speedLevels,type Direction,type Command,type Side,type Status} from './protocol'

const pad=[
  ['q','turn_left', RotateCcw],['w','forward',ArrowUp],['e','turn_right',RotateCw],
  ['a','left',ArrowLeft],['','stop',Square],['d','right',ArrowRight],
  ['','',null],['s','back',ArrowDown]
] as const
export const bindings = Object.fromEntries(pad.filter(row=>row[0]).map(([key,dir])=>[key,dir])) as Record<string,Direction>
export type Tool='底盘'|'机械臂'|'夹爪'
type Props={
  status:Status|null,demo:boolean,dir:Direction,speed:number,canEnable:boolean,busy:boolean,
  onSpeed:(s:number)=>void,onPress:(d:Direction,id:string)=>void,onRelease:(id:string)=>void,onEnable:()=>void,
  stop:()=>void,onStep:(cmd:Command)=>void,tool:Tool,onTool:(t:Tool)=>void
}
function Choice({values,step,onChange,unit}:{values:number[],step:number,onChange:(v:number)=>void,unit:string}){
  return <div className="choices">{values.map(v=><button key={v} className={step===v?'selected':''} onClick={()=>onChange(v)}>{v}{unit}</button>)}</div>
}
export function Controls(p:Props) {
  const {status:s,tool}=p
  const [side,setSide]=useState<Side>('left')
  const [joint,setJoint]=useState(1)
  const [step,setStep]=useState(1)
  const [grip,setGrip]=useState(5)
  const enabled=!!s?.enabled
  const canMove=enabled&&!p.busy
  const arm=fresh(s,'arm_'+side)?s?.data.feedback[`arm_${side}`].pos:null
  const gripPos=fresh(s,'gripper_'+side)?s?.data.feedback[`gripper_${side}`].pos:null
  const i=speedLevels.indexOf(p.speed)
  const hint=!s?'连接机器人或进入模拟练习后可使能。':s.reason||(!enabled?'使能将释放底盘刹车，请先确认周围安全。':(p.busy?'正在执行单步动作，请等待反馈。':'按 Esc 或切出窗口将停控并释放控制权。'))
  return <section className="panel controls side-panel">
    <h2><SlidersHorizontal/>运动控制<span className={'badge push '+(enabled?'amber':'')}>{enabled?<UnlockKeyhole/>:<LockKeyhole/>}{enabled?'已使能':'只读'}</span></h2>
    <div className="switcher">{(['底盘','机械臂','夹爪'] as Tool[]).map(t=><button className={tool===t?'selected':''} key={t} disabled={p.dir!=='stop'} onClick={()=>p.onTool(t)}>{t}</button>)}</div>
    {tool==='底盘'? <div className="drive">
      <div className="small-heading">移动速度<span className="number">{fmt(p.speed,2)} m/s</span></div>
      <div className="choices">{speedLevels.map((v,k)=><button key={v} disabled={p.dir!=='stop'} className={i===k?'selected':''} onClick={()=>p.onSpeed(v)}>{['低速','中速','高速'][k]}</button>)}</div>
      <div className="muted rotation">转动速度 <span>{fmt(angular[i],2)} rad/s</span></div>
      <div className="pad">
        {pad.map(([k,d,Icon])=>Icon&&d?<button key={d} title={directionNames[d]} aria-label={directionNames[d]}
          disabled={d==='stop'?!enabled:!canMove}
          className={(d==='stop'?'halt':p.dir===d?'pushed':'')+(k==='s'?' last':'')}
          onPointerDown={e=>{
            if(e.button!==0||!e.isPrimary)return
            if(d==='stop'){p.stop();return}
            e.currentTarget.setPointerCapture(e.pointerId)
            p.onPress(d,'p'+e.pointerId)
          }}
          onLostPointerCapture={e=>p.onRelease('p'+e.pointerId)}
          onPointerUp={e=>p.onRelease('p'+e.pointerId)}
          onPointerCancel={e=>p.onRelease('p'+e.pointerId)}
          onContextMenu={e=>e.preventDefault()}
          onClick={e=>{if(d==='stop'&&e.detail===0)p.stop()}}>
          {k&&<kbd>{k.toUpperCase()}</kbd>}<Icon size={d==='stop'?18:23} fill={d==='stop'?'currentColor':'none'}/>{directionNames[d]}</button>:null)}
      </div>
      <div className="muted usage"><Keyboard/>按住移动，松开停止</div>
    </div>:<>
      <div className="choices">{(['left','right'] as Side[]).map(key=><button key={key} className={side===key?'selected':''} onClick={()=>setSide(key)}>{key==='left'?'左':'右'}{tool==='夹爪'?'夹爪':'臂'}</button>)}</div>
      {tool==='机械臂'? <div className="joints">
        <div className="small-heading">选择关节<span className="muted">当前角度</span></div>
        <div className="joint-grid">{Array.from({length:7},(_,j)=><button key={j} className={joint===j+1?'selected':''} onClick={()=>setJoint(j+1)}>J{j+1} <strong>{arm?fmt(arm[j]*180/Math.PI)+'°':'—'}</strong></button>)}</div>
        <div className="small-heading">单次步进</div>
        <Choice values={[1,2,5]} step={step} unit="°" onChange={setStep}/>
        <div className="step">{[-1,1].map(d=><button key={d} disabled={!canMove||!arm} onClick={()=>p.onStep({op:'jog',arm:side,joint,delta:d*step})}>{d<0?<Minus/>:<Plus/>} J{joint} · {step}°</button>)}</div>
      </div>:<div className="gripper">
        <div className="small-heading">当前开度<span className="number">{fmt(gripPos)} %</span></div>
        <div className="grip-diagram"><i style={{transform:'translateX(-'+(gripPos??0)*0.44+'px)'}}/><i style={{transform:'translateX('+(gripPos??0)*0.44+'px)'}}/></div>
        <div className="small-heading">开度增量</div>
        <Choice values={[2,5,10]} step={grip} unit="%" onChange={setGrip}/>
        <div className="step">{[-1,1].map(d=><button key={d} disabled={!canMove||gripPos==null||(d<0?gripPos<.2:gripPos>99.8)} onClick={()=>p.onStep({op:'grip',arm:side,delta:d*grip})}>{d<0?<><ChevronsRightLeft/>闭合</>:<><ChevronsLeftRight/>张开</>} {grip}%</button>)}</div>
      </div>}
      <div className="muted usage">单击执行一步，请留意夹伤风险</div>
    </>}
    <div className="enable-zone"><p className={s?.reason?'caution':''}>{hint}</p>
      {enabled?<button className="btn danger-light" onClick={p.stop}><LockKeyhole/>停止并释放控制</button>:
        <button className="btn primary" disabled={!p.canEnable} onClick={p.onEnable}><UnlockKeyhole/>{p.demo?'使能模拟控制':'申请控制并使能'}</button>}
    </div>
  </section>
}
