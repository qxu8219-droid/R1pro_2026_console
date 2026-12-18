const {test}=require('node:test')
const assert=require('node:assert/strict')
const {simulate,simulated,jointData,motionBusy,toRadians,withinLimits}=require('../src/protocol.ts')

const start=()=>simulate(simulated(),{op:'arm'},0)
const pulse={op:'pulse',dir:'stop',speed:.03}

test('Simulator reports the version of this release',()=>{
  assert.equal(simulated().data.version,require('../package.json').version)
})

test('Joint feedback follows group and range, whatever its age',()=>{
  const s=start()
  for(const [group,n] of [['left',7],['right',7],['torso',4]]){
    assert.equal(jointData(s,group).length,n)
    assert.equal(s.data.joint_limits[group].length,n)
  }
  s.data.feedback.arm_right.pos[1]=toRadians(8.8)
  assert.equal(withinLimits(s,'right',2,1),false)
  assert.equal(withinLimits(s,'right',2,-1),true)
  s.data.ros.feedback_age_s.arm_left=9.5
  s.data.ros.feedback_age_s.torso=9.5
  assert.equal(jointData(s,'left').length,7)
  assert.equal(jointData(s,'torso').length,4)
  assert.equal(withinLimits(s,'left',1,1),true)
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

test('Distance steps respect speed and direction until a new direction replaces them',()=>{
  let r=simulate(start(),{op:'step',dir:'right',mm:60,speed:.06},0)
  assert.equal(r.data.step.active,true)
  const duration=r.exercise.duration
  r=simulate(r,pulse,duration/2)
  assert.equal(r.data.step.traveled_mm,30)
  assert.equal(r.data.feedback.chassis.vx,0)
  assert.equal(r.data.feedback.chassis.vy,-.06)
  const stopped=simulate(r,{op:'stop'},duration*.6)
  assert.equal(stopped.data.feedback.chassis.vy,0)
  assert.equal(motionBusy(stopped),false)
  r=simulate(r,{op:'pulse',dir:'forward',speed:.1},duration/2)
  assert.equal(r.data.step.active,false)
  assert.equal(r.data.feedback.chassis.vx,.1)
  assert.equal(r.data.feedback.chassis.vy,0)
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

test('Gripper hold ends by time and does not block other movement',()=>{
  let s=simulate(start(),{op:'grip',arm:'right',delta:-2},10)
  assert.ok(motionBusy(s))
  assert.equal(s.data.feedback.gripper_right.pos,63)
  s=simulate(s,{op:'pulse',dir:'forward',speed:.03},700)
  assert.equal(s.data.feedback.chassis.vx,.03)
  assert.ok(motionBusy(s))
  assert.ok(!motionBusy(simulate(s,pulse,1510)))
  assert.ok(!motionBusy(simulate(s,{op:'stop'},1000)))
})
