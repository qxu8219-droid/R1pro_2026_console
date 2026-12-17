import {degrees,fmt,jointData,type Group,type Status} from './protocol'

const groups:Record<Group,string> = {left:'左臂',right:'右臂',torso:'躯干'}

export function JointFeedback({s,group,select}:{s:Status|null,group:Group,select:(key:Group)=>void}){
  const angles=jointData(s,group)
  const limits=s?.data.joint_limits[group]
  const active=s?.data.arm_jog
  return <section className="joint-feedback" aria-label="关节反馈">
    <div className="joint-tabs">{(Object.keys(groups) as Group[]).map(k=>
      <button key={k} aria-label={'查看'+groups[k]+'反馈'} aria-pressed={group===k} onClick={()=>select(k)}>{groups[k]}</button>
    )}</div>
    <div className="joint-legend"><span>关节</span><span>限位范围 (°)</span><span>当前角度</span></div>
    <div className="joint-rows">
      {Array.from({length:group==='torso'?4:7},(_,index)=>{
        const q=angles?.[index],range=limits?.[index]
        const current=q!=null&&Number.isFinite(q)?degrees(q):null
        const lo=range?degrees(range[0]):null,hi=range?degrees(range[1]):null
        const margin=lo!=null&&hi!=null&&current!=null?Math.min(current-lo,hi-current):null
        const near=margin!=null&&margin<5
        const fraction=range&&q!=null?100*Math.min(1,Math.max(0,(q-range[0])/(range[1]-range[0]))):null
        const label=margin!=null&&margin<0?'已超限':near?'接近限位':''
        const moving=active?.active&&active.arm===group&&active.joint===index+1
        return <div key={index} className={'joint-row'+(near?' near-limit':'')+(moving?' moving':'')}
          title={margin==null?'暂无完整反馈':label+' 距最近限位 '+fmt(margin,2)+'°'}>
          <strong>J{index+1}</strong>
          <div className="joint-bounds">
            <span>{fmt(lo)}</span><span>{fmt(hi)}</span>
            <div className="rail">{fraction!=null&&<i style={{left:fraction+'%'}}/>}</div>
          </div>
          <span className="joint-angle">{near&&<b aria-label={label}>!</b>}{current==null?'—':fmt(current)+'°'}</span>
        </div>
      })}
    </div>
    {s&&!angles&&<p className="feedback-stale">未收到有效关节反馈</p>}
  </section>
}
