const { test } = require('node:test')
const assert = require('node:assert/strict')
const { spawnSync } = require('node:child_process')
const fs = require('node:fs')
const os = require('node:os')
const path = require('node:path')
const { RobotSession, validateCommand, commandFor, parseModel, fingerprint } = require('../desktop/transport.cjs')
const { loadRobotConfig } = require('../desktop/config.cjs')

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
test('Only the bundled SSH scripts run and each composed source compiles without ROS', () => {
  assert.throws(()=>commandFor('other'))
  for(const name of ['guard','camera','model']){
    const script=commandFor(name)
    const src=Buffer.from(script.match(/b64decode\('([A-Za-z0-9+/=]+)'\)/)[1], 'base64')
    const check=spawnSync('python3',['-c','import sys;compile(sys.stdin.read(), "ssh", "exec")'],{input:src})
    assert.equal(check.status,0,String(check.stderr))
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
test('Robot-side source includes the motion planners without local imports',()=>{
  const code=commandFor('guard')
  const src=Buffer.from(code.match(/b64decode\('([A-Za-z0-9+/=]+)'\)/)[1], 'base64').toString()
  assert.match(src,/class ArmKinematics:/)
  assert.match(src,/class DistanceStep:/)
  assert.ok(Buffer.byteLength(code)<120*1024)
})
