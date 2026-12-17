export type Side = 'left' | 'right'
export type Direction = 'forward'|'back'|'left'|'right'|'turn_left'|'turn_right'|'stop'
export type Level = 'info'|'error'|'warn'
export type Entry = {level:Level, message:string, time:string}
export type ModelData = {urdf:string, meshes:Record<string,Uint8Array>}
export type Login = {host:string, username:string, password:string}
export type Command = {op:'arm'|'stop'} | {op:'pulse',dir:Direction,speed:number} |
  {op:'jog',arm:Side,joint:number,delta:number} | {op:'grip',arm:Side,delta:number}
export type Status = {
  type:'status', stamp:number, sdk:string, mode:number|null, torso:number[]|null, hdas:number|null,
  enabled:boolean, reason:string,
  data:{
    version:string, dry_run:boolean, t:number,
    state:{mode:string,brake_engaged:boolean|null,has_owner:boolean,is_owner:boolean,armed_elapsed_s:number|null},
    ros:{online:boolean,control_ready:boolean,feedback_age_s: Record<string,number|null>},
    feedback:{
      bms:{soc:number,voltage:number,current:number},
      faults:{active:unknown[]},
      chassis:{vx:number,vy:number,wz:number},
      arm_left:{pos:number[]},arm_right:{pos:number[]},ee_left:{pos:number[]},ee_right:{pos:number[]},
      gripper_left:{pos:number,effort:number},gripper_right:{pos:number,effort:number}
    },
    arm_jog:{active:boolean,status:string}, step:{active:boolean},ee_step:{active:boolean}
  }
}
export type Notice = Status | {type:'closed',reason:string} | {type:'event',level:Level,message:string}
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
export function simulated():Status {
  return {
    type:'status',stamp:0,sdk:'2.4.0',mode:5,hdas:0,torso:[0.73,-1.8,-1.08,0],enabled:false,reason:'',
    data:{version:'1.0.0',dry_run:true,t:0,state:{mode:'disarmed',brake_engaged:true,has_owner:false,is_owner:false,armed_elapsed_s:null},
      ros:{online:true,control_ready:true,feedback_age_s:Object.fromEntries(Object.keys(feedbackNames).map((k,i)=>[k,0.005+i*.002]))},
      feedback:{bms:{soc:78,voltage:51.8,current:6.5},faults:{active:[]},chassis:{vx:0,vy:0,wz:0},
        arm_left:{pos:[0.14,0.45,-0.3,-1.57,0.32,0,0.2]},arm_right:{pos:[-0.14,-0.45,0.3,-1.57,-0.32,0,-0.2]},
        ee_left:{pos:[0.35,0.26,0.91]},ee_right:{pos:[0.35,-0.26,0.91]},
        gripper_left:{pos:45,effort:0},gripper_right:{pos:65,effort:0}},
      arm_jog:{active:false,status:'idle'},step:{active:false},ee_step:{active:false}}
  }
}
export function simulate(s:Status,c:Command):Status {
  const next=structuredClone(s), f=next.data.feedback
  if(c.op==='arm' || c.op==='stop'){
    next.enabled=c.op==='arm'
    next.data.state={mode:next.enabled?'armed':'disarmed',has_owner:next.enabled,is_owner:next.enabled,brake_engaged:!next.enabled,armed_elapsed_s:null}
    f.chassis={vx:0,vy:0,wz:0}
  }else if(next.enabled){
    if(c.op==='pulse'){
      const w=angular[speedLevels.indexOf(c.speed)]
      f.chassis={vx:c.dir==='forward'?c.speed:c.dir==='back'?-c.speed:0,vy:c.dir==='left'?c.speed:c.dir==='right'?-c.speed:0,wz:c.dir==='turn_left'?w:c.dir==='turn_right'?-w:0}
    }else if(c.op==='jog'){
      f[`arm_${c.arm}`].pos[c.joint-1]+=c.delta*Math.PI/180
    }else if(c.op==='grip'){
      const g=f[`gripper_${c.arm}`]
      g.pos=Math.max(0,Math.min(100,g.pos+c.delta))
    }
  }
  return next
}
