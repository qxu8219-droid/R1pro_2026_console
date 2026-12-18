import metadata from '../package.json' with {type:'json'}

export type Side = 'left' | 'right'
export type Direction = 'forward'|'back'|'left'|'right'|'turn_left'|'turn_right'|'stop'
export type Level = 'info'|'error'|'warn'
export type Entry = {level:Level, message:string, time:string}
export type ModelData = {urdf:string, meshes:Record<string,Uint8Array>}
export type Login = {host:string, username:string, password:string}
export type Group = Side|'torso'
export type Axis = 'x'|'y'|'z'
export type Translation = Exclude<Direction,'turn_left'|'turn_right'|'stop'>
export type Travel = {op:'step', dir:Translation, mm:number, speed:number}
export const eeSpeedLevels = [7.5,15,30] as const
export type EeSpeed = typeof eeSpeedLevels[number]
export type EndMove = {op:'ee', arm:Side, axis:Axis, mm:number, speed_mm_s:EeSpeed}
export type JointMove = {op:'jog',arm:Side,joint:number,delta:number}
export type StepOp = 'step'|'ee'|'jog'|'grip'
type Motion = {active:boolean,status:'idle'|'planning'|'running'|'holding'|'incomplete'|'done',progress:number}
type Bounds = [number,number][]
export type PausePhase = 'requested'|'confirmed'
export type Command = {op:'arm'} | {op:'stop'} | {op:'pause'} | {op:'pulse',dir:Direction,speed:number} |
  Travel | EndMove | JointMove | {op:'grip',arm:Side,delta:number}
export type Status = {
  exercise?:{cmd:Travel|EndMove|JointMove, start:number, duration:number, from:number},
  type:'status', stamp:number, sdk:string, mode:number|null, torso:number[]|null, hdas:number|null,
  enabled:boolean, reason:string,
  data:{
    version:string, dry_run:boolean, t:number,
    state:{mode:string,brake_engaged:boolean|null,brake_requested?:boolean,control_paused?:boolean,
      has_owner:boolean,is_owner:boolean,armed_elapsed_s:number|null},
    ros:{online:boolean,control_ready:boolean,feedback_age_s: Record<string,number|null>},
    feedback:{
      bms:{soc:number,voltage:number,current:number},
      faults:{active:unknown[]},
      chassis:{vx:number,vy:number,wz:number},
      arm_left:{pos:number[],vel?:number[]},arm_right:{pos:number[],vel?:number[]},
      ee_left:{pos:number[],frame:string},ee_right:{pos:number[],frame:string},
      gripper_left:{pos:number,effort:number},gripper_right:{pos:number,effort:number}
    },
    joint_limits: Partial<Record<Group,Bounds>>,
    arm_jog:Motion & {arm?:Side,joint?:number,delta_deg?:number,traveled_deg?:number},
    step:Motion & {dir?:Translation,mm?:number,traveled_mm?:number},
    ee_step:Motion & {arm?:Side,mm?:number,speed_mm_s?:EeSpeed,displacement_mm?:number,lateral_mm?:number,axis?:Axis,reason:string,
      reference_ready?:Record<Side,boolean>},
    grip:{active:boolean,until?:number}
  }
}
export type Notice = Status | {type:'closed',reason:string} |
  {type:'event',level:Level,message:string,code?:'plan_rejected'|'native_pause'|'native_stop'|'stop_unconfirmed',op?:StepOp,stamp?:number}
declare global {
  interface Window { robot?: {
    defaults:()=>Promise<Pick<Login,'host'|'username'>|null>,
    connect:(options:Login)=>void, disconnect:()=>void, command:(cmd:Command & {stamp?:number})=>void,
    camera:(id:string)=>Promise<string|null>, model:()=>Promise<ModelData>,listen:(fn:(msg:Notice)=>void)=>()=>void
  } }
}
export const directionNames = {forward:'前进',back:'后退',left:'左移',right:'右移',turn_left:'左转',turn_right:'右转',stop:'停止'}
export const speedLevels = [0.03,0.06,0.1]
export const angular = [0.1,0.2,0.3]
export const maxEeStepMm = 200
export function validEeStep(mm:number) {
  return Number.isInteger(mm)&&mm!==0&&Math.abs(mm)<=maxEeStepMm
}
export const cameraNames = {head_left:'头部左目',head_right:'头部右目',wrist_left:'左腕',wrist_right:'右腕'}
export const feedbackNames:Record<string,string> = {
  chassis:'底盘速度',arm_left:'左臂关节',arm_right:'右臂关节',gripper_left:'左夹爪',gripper_right:'右夹爪',
  bms:'电池管理',faults:'底盘故障反馈',ee_left:'左臂末端',ee_right:'右臂末端'
}
export function fresh(s: Status|null, name:string) {
  const age=s?.data.ros.feedback_age_s[name]
  return !!s && name in s.data.feedback && age != null && age>=0 && age<(name==='bms'||name==='faults'?2.2:0.35)
}
export function fmt(v?:number|null,digits=1) {
  return v!=null && Number.isFinite(v) ? v.toFixed(digits) : '—'
}
export const degrees=(radians:number)=>radians*180/Math.PI
export const toRadians=(angle:number)=>angle*Math.PI/180
export function jointData(s:Status|null, group:Group) {
  if(!s)return null
  if(group==='torso'){
    const age=s.data.ros.feedback_age_s.torso
    return age!=null&&age>=0&&age<.35?s.torso:null
  }
  return fresh(s,'arm_'+group)?s.data.feedback[`arm_${group}`].pos:null
}
export function motionBusy(s:Status|null) {
  return !!s && (s.data.state.control_paused===true || s.data.step.active || s.data.ee_step.active || s.data.arm_jog.active || s.data.grip.active)
}
export function chassisStationary(s:Status|null) {
  const v=s?.data.feedback.chassis
  return !!v && [v.vx,v.vy,v.wz].every(value=>Number.isFinite(value)&&Math.abs(value)<.01)
}
export function precisionReady(s:Status|null, op:StepOp, side:Side) {
  if(!s||s.data.state.control_paused)return false
  const age=(key:string)=>{
    const value=s.data.ros.feedback_age_s[key]
    return value!=null&&value>=0&&value<.1
  }
  if(!age('chassis')||!fresh(s,'chassis')||!chassisStationary(s))return false
  if(op==='step')return true
  if(op==='grip')return fresh(s,'gripper_'+side)
  if(!age('torso')||!age('arm_'+side)||!jointData(s,side)||!jointData(s,'torso'))return false
  return op==='jog'||(age('ee_'+side)&&s.data.feedback[`ee_${side}`]?.frame==='base_link'&&
    !s.data.ee_step.reason&&s.data.ee_step.reference_ready?.[side]!==false)
}
export function withinLimits(s:Status|null, side:Side, joint:number, delta:number) {
  const angle=jointData(s,side)?.[joint-1]
  const limits=s?.data.joint_limits[side]?.[joint-1]
  if(!limits||angle==null)return false
  const next=angle+toRadians(delta)
  return angle>=limits[0]&&angle<=limits[1]&&next>=limits[0]&&next<=limits[1]
}
function idle():Motion {return {active:false,status:'idle',progress:0}}
export function simulated():Status {
  const left:Bounds=[[-4.4331467075,1.2915467075],[-.1570467075,3.1241467075],
    [-2.3387427075,2.3387427075],[-2.0769467075,.3316467075],[-2.3387427075,2.3387427075],
    [-1.0297447075,1.0297447075],[-1.5533467075,1.5533467075]]
  const right:Bounds=left.slice()
  right[1]=[-left[1][1],-left[1][0]]
  const torso:Bounds=[[-1.1170467075,1.8151467075],[-2.7750467075,2.5132467075],
    [-1.8151467075,1.5533467075],[-3.0368467075,3.0368467075]]
  return {
    type:'status',stamp:0,sdk:'2.4.0',mode:5,hdas:0,torso:[0.73,-1.8,-1.08,0],enabled:false,reason:'',
    data:{version:metadata.version,dry_run:true,t:0,state:{mode:'disarmed',brake_engaged:true,has_owner:false,is_owner:false,armed_elapsed_s:null},
      ros:{online:true,control_ready:true,feedback_age_s:{torso:.005,...Object.fromEntries(Object.keys(feedbackNames).map((k,i)=>[k,0.005+i*.002]))}},
      feedback:{bms:{soc:78,voltage:51.8,current:6.5},faults:{active:[]},chassis:{vx:0,vy:0,wz:0},
        arm_left:{pos:[0.14,0.45,-0.3,-1.57,0.32,0,0.2]},arm_right:{pos:[-0.14,-0.45,0.3,-1.57,-0.32,0,-0.2]},
        ee_left:{frame:"base_link",pos:[0.35,0.26,0.91]},ee_right:{frame:"base_link",pos:[0.35,-0.26,0.91]},
        gripper_left:{pos:45,effort:0},gripper_right:{pos:65,effort:0}},
      joint_limits:{left,right,torso},arm_jog:idle(),step:idle(),ee_step:{...idle(),reason:''},grip:{active:false}}
  }
}

function exerciseFrame(s:Status, now:number) {
  if(!s.exercise)return
  const {cmd,start,duration,from}=s.exercise
  const u=Math.min(1,Math.max(0,(now-start)/duration))
  const progress=u**4*(35-84*u+70*u*u-20*u**3)
  const phase:Motion={progress,status:u<1?'running':'done',active:u<1}
  const f=s.data.feedback
  if(cmd.op==='jog'){
    f[`arm_${cmd.arm}`].pos[cmd.joint-1]=from+toRadians(cmd.delta)*progress
    s.data.arm_jog={...phase,arm:cmd.arm,joint:cmd.joint,delta_deg:cmd.delta}
  }else if(cmd.op==='ee'){
    f[`ee_${cmd.arm}`].pos['xyz'.indexOf(cmd.axis)]=from+cmd.mm*progress/1000
    s.data.ee_step={...phase,arm:cmd.arm,axis:cmd.axis,mm:cmd.mm,speed_mm_s:cmd.speed_mm_s,displacement_mm:cmd.mm*progress,reason:''}
  }else{
    const v=140*u**3*(1-u)**3*cmd.mm/duration
    f.chassis={vx:cmd.dir==='forward'?v:cmd.dir==='back'?-v:0,
      vy:cmd.dir==='left'?v:cmd.dir==='right'?-v:0,wz:0}
    s.data.step={...phase,dir:cmd.dir,mm:cmd.mm,traveled_mm:cmd.mm*progress}
  }
  if(u===1)delete s.exercise
}

export function simulate(s:Status,c:Command,now=performance.now()):Status {
  const next=structuredClone(s), f=next.data.feedback
  if(c.op==='arm'||c.op==='stop'||c.op==='pause'){
    next.enabled=c.op==='arm'
    next.data.state={mode:next.enabled?'armed':'disarmed',has_owner:next.enabled,is_owner:next.enabled,brake_engaged:!next.enabled,armed_elapsed_s:null}
    f.chassis={vx:0,vy:0,wz:0}
    delete next.exercise
    next.data.grip={active:false}
    Object.assign(next.data,{arm_jog:idle(),step:idle(),ee_step:{...idle(),reason:''}})
  }else if(next.enabled&&next.data.grip.active){
    if(now>=(next.data.grip.until??0))next.data.grip={active:false}
  }else if(next.enabled&&next.exercise){
    exerciseFrame(next,now)
  }else if(next.enabled){
    if(c.op==='pulse'){
      if(c.dir!=='stop')next.data.step=idle()
      const w=angular[speedLevels.indexOf(c.speed)]
      f.chassis={vx:c.dir==='forward'?c.speed:c.dir==='back'?-c.speed:0,vy:c.dir==='left'?c.speed:c.dir==='right'?-c.speed:0,wz:c.dir==='turn_left'?w:c.dir==='turn_right'?-w:0}
    }else if(c.op==='grip'){
      const g=f[`gripper_${c.arm}`]
      next.data.grip={active:true,until:now+1500}
      g.pos=Math.max(0,Math.min(100,g.pos+c.delta))
    }else{
      if(c.op==='jog'&&!withinLimits(s,c.arm,c.joint,c.delta))return s
      if(c.op==='ee'){
        // Requests from before the speed selector used the low setting.
        const {speed_mm_s=eeSpeedLevels[0]}=c
        if(!validEeStep(c.mm)||!eeSpeedLevels.includes(speed_mm_s))return s
        c={...c,speed_mm_s}
      }
      const d=c.op==='jog'?toRadians(Math.abs(c.delta)):0
      const duration=c.op==='step'?Math.max(750,2.1875*c.mm/c.speed):
        c.op==='ee'?Math.max(700,2.1875*1000*Math.abs(c.mm)/c.speed_mm_s):
        1000*Math.max(.7,2.1875*d/.15,Math.sqrt(7.514*d/.5),Math.cbrt(52.5*d/2.5))
      const from=c.op==='jog'?f[`arm_${c.arm}`].pos[c.joint-1]:
        c.op==='ee'?f[`ee_${c.arm}`].pos['xyz'.indexOf(c.axis)]:0
      Object.assign(next.data,{arm_jog:idle(),step:idle(),ee_step:{...idle(),reason:''}})
      next.exercise={cmd:c,start:now,duration,from}
      exerciseFrame(next,now)
    }
  }
  return next
}
