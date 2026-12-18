const {test}=require('node:test')
const assert=require('node:assert/strict')
const {simulate,simulated,jointData,motionBusy,toRadians,withinLimits}=require('../src/protocol.ts')

const start=()=>simulate(simulated(),{op:'arm'},0)
const pulse={op:'pulse',dir:'stop',speed:.03}

test('Simulator reports the version of this release',()=>{
  assert.equal(simulated().data.version,require('../package.json').version)
})

test('Joint feedback follows group, range and data expiry',()=>{
  const s=start()
  for(const [group,n] of [['left',7],['right',7],['torso',4]]){
    assert.equal(jointData(s,group).length,n)
    assert.equal(s.data.joint_limits[group].length,n)
  }
  s.data.feedback.arm_right.pos[1]=toRadians(8.8)
  assert.equal(withinLimits(s,'right',2,1),false)
  assert.equal(withinLimits(s,'right',2,-1),true)
  s.data.ros.feedback_age_s.arm_left=.36
  s.data.ros.feedback_age_s.torso=.35
  assert.equal(jointData(s,'left'),null)
  assert.equal(jointData(s,'torso'),null)
  assert.equal(withinLimits(s,'left',1,1),false)
  delete s.data.joint_limits.right
  assert.equal(withinLimits(s,'right',1,1),false)
})

test('Simulation interpolates a joint and stops without jumping to the goal',()=>{
  const s=start(), from=jointData(s,'left')[0]
  let r=simulate(s,{op:'jog',arm:'left',joint:1,delta:5},0)
  assert.equal(jointData(r,'left')[0],from)
  r=simulate(r,pulse,r.exercise.duration/2)
  assert.ok(Math.abs(jointData(r,'left')[0]-from-toRadians(2.5))<1e-6)
  const held=jointData(r,'left')[0]
  r=simulate(r,{op:'stop'},900)
  assert.equal(motionBusy(r),false)
  assert.equal(jointData(simulate(r,pulse,3000),'left')[0],held)
})

test('Distance steps respect speed, direction and abort, concurrent pulses cannot override',()=>{
  let r=simulate(start(),{op:'step',dir:'right',mm:60,speed:.06},0)
  assert.equal(r.data.step.active,true)
  const duration=r.exercise.duration
  r=simulate(r,{op:'pulse',dir:'forward',speed:.1},duration/2)
  assert.equal(r.data.step.traveled_mm,30)
  assert.equal(r.data.feedback.chassis.vx,0)
  assert.equal(r.data.feedback.chassis.vy,-.06)
  const stopped=simulate(r,{op:'stop'},duration*.6)
  assert.equal(stopped.data.feedback.chassis.vy,0)
  assert.equal(motionBusy(stopped),false)
  r=simulate(r,pulse,duration)
  assert.equal(r.data.step.traveled_mm,60)
  assert.equal(motionBusy(r),false)
})

test('Simulated end-effector move only offsets the selected coordinate, in millimetres',()=>{
  const s=start()
  const first=simulate(s,{op:'ee',axis:'y',arm:'right',mm:-10,speed_mm_s:7.5},0)
  assert.ok(first.exercise.duration >= 2.1875*1000*10/7.5)
  const mid=simulate(first,pulse,first.exercise.duration/2)
  assert.equal(mid.data.ee_step.displacement_mm,-5)
  const r=simulate(mid,pulse,first.exercise.duration)
  assert.equal(r.data.ee_step.status,'done')
  assert.deepEqual(r.data.feedback.ee_right.pos,[.35,-.27,.91])
  assert.deepEqual(r.data.feedback.ee_left,s.data.feedback.ee_left)
})

test('Simulation accepts signed 200 mm steps and rejects invalid magnitudes',()=>{
  const s=start()
  const ee={op:'ee',axis:'x',arm:'left',speed_mm_s:7.5}
  for(const mm of [-201,-1.5,0,201]){
    assert.equal(motionBusy(simulate(s,{...ee,mm},0)),false)
  }
  for(const mm of [-200,200]){
    const running=simulate(s,{...ee,mm},0)
    assert.ok(running.exercise.duration>=58333)
    const done=simulate(running,pulse,running.exercise.duration)
    assert.equal(done.data.ee_step.status,'done')
    assert.equal(done.data.ee_step.displacement_mm,mm)
    assert.equal(done.data.feedback.ee_left.pos[0],.35+mm/1000)
  }
})

test('End-effector speed is independent of chassis pulses and fixed for the step',()=>{
  const ee={op:'ee',axis:'y',arm:'right',mm:-200}
  assert.equal(motionBusy(simulate(start(),ee,0)),false)
  for(const speed_mm_s of [0,.06,45,'30',null,NaN]){
    assert.equal(motionBusy(simulate(start(),{...ee,speed_mm_s},0)),false)
  }
  for(const [speed_mm_s,ms] of [[7.5,58333.333],[15,29166.667],[30,14583.333]]){
    const running=simulate(start(),{...ee,speed_mm_s},0)
    assert.ok(Math.abs(running.exercise.duration-ms)<.01)
    const mid=simulate(running,{...pulse,speed:.1},running.exercise.duration/2)
    assert.equal(mid.data.ee_step.speed_mm_s,speed_mm_s)
    assert.equal(mid.data.ee_step.displacement_mm,-100)
    const done=simulate(mid,pulse,running.exercise.duration)
    assert.equal(done.data.ee_step.status,'done')
    assert.equal(done.data.ee_step.displacement_mm,-200)
  }
  const short=simulate(start(),{...ee,mm:1,speed_mm_s:30},0)
  assert.equal(short.exercise.duration,700)
})

test('Precision buttons reject stale motion feedback before sending',()=>{
  const {precisionReady}=require('../src/protocol.ts')
  const s=start()
  assert.ok(precisionReady(s,'ee','left'))
  s.data.ros.feedback_age_s.ee_left=.1
  assert.equal(precisionReady(s,'ee','left'),false)
  assert.ok(precisionReady(s,'ee','right'))
  s.data.ros.feedback_age_s.torso=.12
  assert.equal(precisionReady(s,'jog','right'),false)
  assert.ok(precisionReady(s,'step','left'))
  s.data.ros.feedback_age_s.chassis=.12
  assert.equal(precisionReady(s,'step','left'),false)
})

test('Only the end-effector on the side awaiting a stable reference is blocked',()=>{
  const {precisionReady}=require('../src/protocol.ts')
  const s=start()
  assert.ok(precisionReady(s,'ee','left'),'simulator without a reference flag')
  s.data.dry_run=false
  assert.equal(precisionReady(s,'ee','right'),false,'missing reference flag cannot authorize motion')
  for(const side of ['left','right']){
    const other=side==='left'?'right':'left'
    s.data.ee_step.reference_ready={[side]:false,[other]:true}
    assert.equal(precisionReady(s,'ee',side),false)
    assert.ok(precisionReady(s,'ee',other))
    for(const op of ['jog','grip','step'])assert.ok(precisionReady(s,op,side))
    s.data.ee_step.reference_ready[side]=true
    assert.ok(precisionReady(s,'ee',side))
  }
})

test('Single actions require a fresh stationary chassis on all three axes',()=>{
  const {precisionReady}=require('../src/protocol.ts')
  for(const op of ['step','jog','ee','grip']){
    for(const key of ['vx','vy','wz']){
      const s=start()
      const ready=()=>precisionReady(s,op,'left')
      for(const value of [.01,-.01,.06,-.06,NaN,undefined]){
        s.data.feedback.chassis[key]=value
        assert.equal(ready(),false,op+' '+key+' '+value)
      }
      s.data.feedback.chassis[key]=-.009
      assert.equal(ready(),true)
      s.data.ros.feedback_age_s.chassis=.1
      assert.equal(ready(),false)
    }
  }
})

test('Gripper exercise blocks other movement until its 1.5 second hold ends',()=>{
  let s=simulate(start(),{op:'grip',arm:'right',delta:-2},10)
  assert.ok(motionBusy(s))
  s=simulate(s,{...pulse,dir:'forward'},700)
  assert.equal(s.data.feedback.chassis.vx,0)
  assert.ok(!motionBusy(simulate(s,pulse,1510)))
  assert.ok(!motionBusy(simulate(s,{op:'stop'},1000)))
})

test('A paused controller retains ownership without accepting motion',()=>{
  const {precisionReady}=require('../src/protocol.ts')
  const s=start()
  Object.assign(s.data.state,{control_paused:true,brake_requested:true})
  assert.ok(motionBusy(s))
  for(const op of ['step','grip','ee','jog'])assert.equal(precisionReady(s,op,'left'),false)
  s.data.state.control_paused=false
  assert.ok(!motionBusy(s))
  assert.ok(precisionReady(s,'step','left'))
  // The local practice mode still stops when leaving the controls.
  const moving=simulate(start(),{...pulse,dir:'forward'},0)
  const stopped=simulate(moving,{op:'pause'},10)
  assert.equal(stopped.enabled,false)
  assert.equal(stopped.data.feedback.chassis.vx,0)
})
