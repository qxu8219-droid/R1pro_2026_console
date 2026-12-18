const { test } = require('node:test')
const assert = require('node:assert/strict')
const { spawnSync } = require('node:child_process')
const { inflateSync } = require('node:zlib')
const fs = require('node:fs')
const os = require('node:os')
const path = require('node:path')
const { RobotSession, validateCommand, commandFor, parseModel, fingerprint } = require('../desktop/transport.cjs')
const { loadRobotConfig } = require('../desktop/config.cjs')

function sourceFor(name) {
  const encoded=commandFor(name).match(/b64decode\('([A-Za-z0-9+/=]+)'\)/)[1]
  const payload=Buffer.from(encoded,'base64')
  return name==='guard' ? inflateSync(payload) : payload
}

test('Only allow the configured input levels and joint numbers', () => {
  assert.equal(validateCommand({op:'stop'}),true)
  for(const dir of ['left','right','forward','back','turn_left','turn_right','stop']){
    assert.equal(validateCommand({op:'pulse',stamp:20,dir,speed:0.06}),true)
  }
  assert.equal(validateCommand({op:'jog',arm:'right',joint:7,delta:-5,stamp:100}),true)
  assert.equal(validateCommand({op:'grip',arm:'left',delta:10,stamp:100}),true)
  for(const cmd of [null, {}, {op:'arm'}, {op:'exec',stamp:1},
    {op:'pulse',stamp:3,dir:'forward',speed:0.11}, {op:'pulse',stamp:4,dir:'stop',speed:NaN},
    {op:'jog',arm:'left',delta:1,joint:0,stamp:15},
    {op:'grip',arm:'both',delta:10,stamp:1}, {op:'grip',arm:'left',delta:100,stamp:1}])
    assert.equal(validateCommand(cmd),false)
})
test('Stale or future motion is discarded, stop is unconditional', () => {
  const s=new RobotSession(()=>{},()=>{}), sent=[]
  s.stream={writable:true,write:x=>!!sent.push(JSON.parse(x))}
  s.stamp=600
  for (const stamp of [100,800,550])s.write({op:'arm',stamp})
  s.write({op:'stop'})
  assert.deepEqual(sent,[{op:'arm',stamp:550},{op:'stop'}])
})
test('Known unsent late actions get a matching nonfatal rejection, never an acknowledgement for motion',()=>{
  const events=[],sent=[]
  const s=new RobotSession(msg=>events.push(msg),()=>{})
  s.stream={writable:true,write:b=>!!sent.push(JSON.parse(b))}
  s.stamp=1500
  s.enabled=true
  const cmd={op:'ee',arm:'left',axis:'z',mm:5,stamp:1199}
  s.write(cmd)
  assert.equal(events[0]?.level,'warn')
  assert.equal(events[0]?.code,'plan_rejected')
  assert.equal(sent.length,0)
  s.write({...cmd,stamp:1501})
  s.write({op:'jog',arm:'left',joint:1,delta:1,stamp:1199})
  s.write({op:'grip',arm:'left',delta:2,stamp:1198})
  s.write({op:'step',dir:'left',speed:.06,mm:50,stamp:1197})
  s.write({op:'pulse',dir:'stop',speed:.06,stamp:1196})
  assert.deepEqual(events.map(e=>[e.op,e.stamp]),[['ee',1199],['jog',1199],['grip',1198],['step',1197]])
  assert.ok(events.every(e=>e.code==='plan_rejected'&&e.level==='warn'))
  assert.equal(sent.length,0)
})
test('Window and renderer stops are idempotent and suspend queued movement until disarmed',()=>{
  const {PassThrough}=require('node:stream')
  const stream=new PassThrough(), sent=[], events=[]
  stream.stderr=new PassThrough()
  stream.write=b=>!!sent.push(JSON.parse(b))
  const s=new RobotSession(msg=>events.push(msg),()=>{},fingerprint(Buffer.from('fake')))
  s.client.connect=()=>{}
  s.client.exec=(_cmd,cb)=>cb(null,stream)
  s.start({host:'192.0.2.2',username:'test',password:'fake'})
  s.client.emit('ready')
  function status(stamp,enabled){
    stream.emit('data',JSON.stringify({type:'status',stamp,enabled,data:{
      feedback:{},ros:{},state:{mode:enabled?'armed':'disarmed'}
    }})+'\n')
  }
  try {
    status(10,true)
    s.write({op:'stop'})
    s.write({op:'stop'})
    status(20,true)
    s.write({op:'pulse',dir:'forward',speed:.03,stamp:20})
    assert.deepEqual(sent,[{op:'stop'}])
    s.write({op:'stop'}) // a new explicit stop must work after a later enabled frame
    assert.deepEqual(sent.map(c=>c.op),['stop','stop'])
    status(30,false)
    s.write({op:'arm',stamp:30})
    s.write({op:'stop'})
    assert.deepEqual(sent.map(c=>c.op),['stop','stop','arm','stop'])
    assert.equal(s.closed,false)
  } finally {clearTimeout(s.timer)}
})
test('SSH status watchdog survives a brief UI gap but requires telemetry every 1500 ms',t=>{
  t.mock.timers.enable({apis:['setTimeout']})
  const {PassThrough}=require('node:stream')
  const stream=new PassThrough(), reasons=[]
  stream.stderr=new PassThrough()
  stream.end=()=>{}
  const s=new RobotSession(()=>{},reason=>reasons.push(reason),fingerprint(Buffer.from('fake')))
  s.client.connect=()=>{}
  s.client.exec=(_cmd,cb)=>cb(null,stream)
  s.start({host:'192.0.2.2',username:'test',password:'fake'})
  s.client.emit('ready')
  const event=m=>stream.emit('data',JSON.stringify(m)+'\n')
  const data={feedback:{},ros:{},state:{mode:'disarmed'}}
  event({type:'status',stamp:1,enabled:false,data})
  t.mock.timers.tick(650)
  assert.equal(s.closed,false)
  event({type:'status',stamp:651,enabled:false,data})
  t.mock.timers.tick(1499)
  assert.equal(s.closed,false)
  event({type:'event',level:'info',message:'ordinary message'})
  t.mock.timers.tick(1)
  assert.equal(s.closed,true)
  assert.match(reasons[0],/反馈超时/)
})
test('Only bundled SSH programs are allowed; Python unpacks and compiles without starting them', () => {
  for(const bad of ['other','../guard','guard;exit'])assert.throws(()=>commandFor(bad))
  // Run only the Python loader. Intercept its inner exec so no bridge code
  // is evaluated, even with the same __name__ as the remote python -c.
  const compileOnly = `
import sys
compiled = []
def capture(source, filename, mode):
    code = compile(source, filename, mode)
    sys.stdout.buffer.write(source)
    return code
scope = {"__name__": "__main__", "__package__": None, "compile": capture, "exec": compiled.append}
exec(sys.stdin.buffer.read(), scope)
assert len(compiled) == 1 and compiled[0].co_filename == sys.argv[1]
assert "__name__" in compiled[0].co_names
`
  for(const name of ['guard','camera','model']){
    const script=commandFor(name)
    const loader=script.match(/exec \/usr\/bin\/python3 -Bu -c "([^"]+)"$/)[1]
    const src=sourceFor(name)
    const check=spawnSync(process.platform==='win32'?'python':'python3',
      ['-IB','-c',compileOnly,'<r1-'+name+'>'],{input:loader})
    assert.equal(check.status,0,String(check.stderr))
    assert.ok(check.stdout.equals(src),name+' loader must compile the complete source')
    assert.doesNotMatch(String(src),/http\.client|8080|r1pro_web_console|requests\./)
  }
})
test('Read only trusted locations, reject malformed overrides and persisted secrets',t=>{
  const root=fs.mkdtempSync(path.join(os.tmpdir(),'r1-settings-'))
  t.after(()=>fs.rmSync(root,{recursive:true,force:true}))
  const file=path.join(root,'configs','local','robot.json')
  fs.mkdirSync(path.dirname(file),{recursive:true})
  const user={host:'192.0.2.11',username:'operator',pin:fingerprint(Buffer.from('test-host-key'))}
  const dev={...user,host:'192.0.2.12'}
  assert.equal(loadRobotConfig(root,root),null)
  fs.writeFileSync(path.join(root,'robot.json'),JSON.stringify(user))
  assert.deepEqual(loadRobotConfig(root,root),user)
  fs.writeFileSync(file,JSON.stringify(dev))
  assert.deepEqual(loadRobotConfig(root),user)
  assert.deepEqual(loadRobotConfig(root,root),dev)
  for(const invalid of [{...dev,password:'unused'}, {...dev,pin:'unverified'}, {...dev,host:'invalid'},
    {...dev,username:'bad user'}, null, [], require('../configs/robot.example.json')]){
    fs.writeFileSync(file,JSON.stringify(invalid))
    assert.equal(loadRobotConfig(root,root),null)
  }
  fs.writeFileSync(file,'{invalid')
  assert.equal(loadRobotConfig(root,root),null)
})
test('A renderer-supplied pin cannot enable SSH without a trusted local pin',()=>{
  const s=new RobotSession(()=>{},()=>{})
  let called=false
  s.client.connect=()=>{called=true}
  s.start({host:'192.0.2.10', username:'operator', password:'unused', pin:fingerprint(Buffer.alloc(32))})
  assert.equal(called,false)
  assert.equal(s.closed,true)
})
test('SSH accepts the configured key at an edited IP and ignores untrusted pins',()=>{
  const trusted=Buffer.from('test-host-key')
  const s=new RobotSession(()=>{},()=>{},fingerprint(trusted))
  let config
  s.client.connect=c=>{config=c}
  s.start({host:'192.0.2.22',username:'operator',password:'unused',pin:fingerprint(Buffer.alloc(32))})
  clearTimeout(s.timer)
  assert.equal(config.host,'192.0.2.22')
  assert.equal(config.hostVerifier(trusted),true)
  assert.equal(config.hostVerifier(Buffer.alloc(32)),false)
})
test('Model parser checks names, lengths, truncation and trailing bytes',()=>{
  const data=(name,n)=>Buffer.concat([Buffer.from(JSON.stringify({urdf:'<robot/>',sizes:{[name]:n}})+'\n'),Buffer.alloc(84)])
  assert.equal(parseModel(data('base_link.STL',84)).meshes['base_link.STL'].length,84)
  for(const b of [Buffer.alloc(0),data('../base.STL',84),data('base.STL',100),data('base.STL',-1),data('base.STL',83)]) assert.throws(()=>parseModel(b))
})
test('Bounded distance and Cartesian commands only allow explicit axes, steps and speeds',()=>{
  const step={op:'step',dir:'forward',speed:.03,mm:10,stamp:200}
  const ee={op:'ee',axis:'y',mm:-5,arm:'right',stamp:201}
  for(const c of [step, {...step,mm:300,dir:'right'},ee,{...ee,mm:20,axis:'z',arm:'left'}])
    assert.equal(validateCommand(c),true)
  for(const c of [{...step,mm:0},{...step,mm:301},{...step,mm:10.5},{...step,dir:'turn_left'},
    {...step,speed:.4},{...step,dir:'stop'},{...ee,mm:0},{...ee,mm:-21},{...ee,mm:'3'},
    {...ee,axis:'roll'},{...ee,arm:'both'},{...ee,stamp:null}])assert.equal(validateCommand(c),false)
})
test('Model download and guard both inline the same ECU-aware SDK selector',()=>{
  for(const entry of ['guard','model']){
    const source=sourceFor(entry).toString()
    assert.ok(source.includes('def read_sdk_model('))
    assert.ok(source.indexOf('def read_sdk_model(')<source.lastIndexOf('read_sdk_model('))
  }
})
test('Robot-side source includes the motion planners without local imports',()=>{
  const code=commandFor('guard')
  const src=sourceFor('guard').toString()
  assert.match(src,/class ArmKinematics:/)
  assert.match(src,/class DistanceStep:/)
  assert.ok(Buffer.byteLength(code)<Buffer.byteLength(src))
  assert.ok(Buffer.byteLength(code)<120*1024)
})

test('Closing with control still active or unconfirmed preserves reason and warns of unconfirmed stop',t=>{
  t.mock.timers.enable({apis:['setTimeout']})
  for(const [fields, warn] of [[{enabled:true},true],[{arming:true},true],[{stopStamp:14},true],[{},false]]){
    const reasons=[]
    const s=Object.assign(new RobotSession(()=>{},m=>reasons.push(m)),fields)
    s.close('反馈通道中断')
    assert.equal(reasons.length,1)
    assert.match(reasons[0],/反馈通道中断/)
    assert.equal(reasons[0].includes('停控未确认'),warn)
  }
})

test('Do not start a model download during the arming handshake',async()=>{
  let called=false
  const s=new RobotSession(()=>{},()=>{})
  s.stamp=90
  s.stream={writable:true,write:()=>true}
  s.client.exec=(_,cb)=>{called=true;cb(new Error('unexpected download'))}
  assert.ok(s.write({op:'arm',stamp:90}))
  await assert.rejects(s.model(),/只读状态/)
  assert.equal(called,false)
})
