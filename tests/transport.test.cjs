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

function fixture(t) {
  const {PassThrough}=require('node:stream')
  const stream=new PassThrough(), sent=[], events=[]
  stream.stderr=new PassThrough()
  stream.write=b=>!!sent.push(JSON.parse(b))
  let ended=false
  stream.end=b=>{ended=true;if(b)stream.write(b)}
  const s=new RobotSession(msg=>events.push(msg),()=>{},fingerprint(Buffer.from('fake')))
  s.client.connect=()=>{}
  s.client.exec=(_cmd,cb)=>cb(null,stream)
  s.start({host:'192.0.2.2',username:'test',password:'fake'})
  s.client.emit('ready')
  t.after(()=>clearTimeout(s.timer))
  const status=(stamp,enabled)=>stream.emit('data',JSON.stringify({type:'status',stamp,enabled,data:{
    feedback:{chassis:{vx:0}},ros:{feedback_age_s:{}},state:{mode:enabled?'armed':'disarmed'}
  }})+'\n')
  return {s,status,sent,events,stream,isEnded:()=>ended}
}

test('Commands are forwarded as issued, without a feedback stamp or a fresh reading',t=>{
  const {s,status,sent,events}=fixture(t)
  assert.equal(validateCommand({op:'arm'}),true)
  status(10,true)
  for(const cmd of [{op:'arm'},{op:'pulse',dir:'forward',speed:.03},
    {op:'step',dir:'left',mm:40,speed:.03},{op:'ee',arm:'right',axis:'z',mm:5,speed_mm_s:7.5},
    {op:'jog',arm:'left',joint:1,delta:1},{op:'grip',arm:'left',delta:2},{op:'stop'}]){
    assert.equal(s.write(cmd),true)
  }
  assert.deepEqual(sent,[{op:'arm'},{op:'pulse',dir:'forward',speed:.03},
    {op:'step',dir:'left',mm:40,speed:.03},{op:'ee',arm:'right',axis:'z',mm:5,speed_mm_s:7.5},
    {op:'jog',arm:'left',joint:1,delta:1},{op:'grip',arm:'left',delta:2},{op:'stop'}])
  assert.deepEqual(events.filter(e=>e.type==='event'&&e.level!=='info'),[])
})

test('A session stays open without telemetry and forwards commands to the last moment',t=>{
  t.mock.timers.enable({apis:['setTimeout']})
  const {s,status,sent,stream}=fixture(t)
  status(1,true)
  t.mock.timers.tick(3600000)
  assert.equal(s.closed,false)
  assert.ok(s.write({op:'pulse',dir:'back',speed:.1}))
  status(2,true)
  assert.deepEqual(sent.map(c=>c.dir),['back'])
  stream.emit('close')
  assert.equal(s.closed,true)
})

test('Out-of-order status frames never replace a newer reading',t=>{
  const {s,status,events}=fixture(t)
  status(5,true)
  status(6,false)
  status(4,true)
  assert.deepEqual(events.filter(e=>e.type==='status').map(e=>e.stamp),[5,6])
  assert.equal(s.enabled,false)
})

test('Closing the session sends nothing to the robot',t=>{
  const {s,status,isEnded}=fixture(t)
  status(10,true)
  s.close('反馈通道中断')
  assert.equal(isEnded(),true)
  assert.equal(s.write({op:'stop'}),false)
  s.close('again')
  for(const enabled of [true,false]){
    const reasons=[], s=new RobotSession(()=>{},m=>reasons.push(m))
    s.enabled=enabled
    s.close('SSH 已断开')
    assert.deepEqual(reasons,['SSH 已断开'])
    s.close()
    assert.equal(reasons.length,1)
  }
})

test('Only the desktop Escape issues a stop; focus, visibility and lock never send a command',async t=>{
  // Run main.cjs against in-memory event emitters, without Electron, SSH or any device files.
  const {EventEmitter}=require('node:events')
  const {PassThrough}=require('node:stream')
  const {runInNewContext}=require('node:vm')
  const app=new EventEmitter(), ipcMain=new EventEmitter()
  const wc=new EventEmitter(), stream=new PassThrough(), events=[], sent=[]
  let ended=false
  const noop=()=>{}
  Object.assign(app,{whenReady:async()=>{},isPackaged:true,getPath:()=>'/unused'})
  ipcMain.handle=noop
  Object.assign(wc,{mainFrame:{},session:{setPermissionRequestHandler:noop},setWindowOpenHandler:noop,
    isDestroyed:()=>false,send:(_,event)=>events.push(event)})
  const win=Object.assign(new EventEmitter(),{webContents:wc,loadFile:noop,isDestroyed:()=>false})
  const electron={app,ipcMain,Menu:{setApplicationMenu:noop},BrowserWindow:class{constructor(){return win}}}
  stream.stderr=new PassThrough()
  stream.write=bytes=>!!sent.push(JSON.parse(bytes))
  stream.end=()=>{ended=true}
  let session
  class OfflineSession extends RobotSession {
    constructor(...args){
      super(...args)
      session=this
      this.client.connect=()=>this.client.emit('ready')
      this.client.exec=(_cmd,cb)=>cb(null,stream)
    }
  }
  const modules={electron,'node:path':path,'./transport.cjs':{RobotSession:OfflineSession},
    './config.cjs':{loadCalibration:()=>null,loadRobotConfig:()=>({pin:fingerprint(Buffer.from('fake'))})}}
  runInNewContext(fs.readFileSync(path.join(__dirname,'../desktop/main.cjs'),'utf8'),
    {require:name=>modules[name],process:{platform:'linux'},__dirname})
  await new Promise(resolve=>setImmediate(resolve))
  t.after(()=>clearTimeout(session.timer))
  const ipc=(name,data)=>ipcMain.emit(name,{sender:wc,senderFrame:wc.mainFrame},data)
  const status=(stamp,enabled)=>stream.emit('data',JSON.stringify({
    type:'status',stamp,enabled,data:{feedback:{},ros:{}}
  })+'\n')
  ipc('connect',{host:'192.0.2.2',username:'test',password:'fake'})
  status(1,false)
  ipc('command',{op:'arm'})
  win.emit('blur')
  win.emit('hide')
  win.emit('minimize')
  wc.emit('before-input-event',{}, {type:'keyDown',key:'Escape'})
  assert.deepEqual(sent,[{op:'arm'}],'no stop is issued while control is not enabled')
  status(2,true)
  ipc('command',{op:'pulse',dir:'forward',speed:.03})
  ipc('command',{op:'pause'})
  wc.emit('before-input-event',{}, {type:'keyDown',key:'Escape'})
  assert.deepEqual(sent.map(c=>c.op),['arm','pulse','stop'])
  assert.equal(events.at(-1).code,'native_stop')
  assert.equal(events.at(-1).level,'warn')
  status(3,false)
  win.emit('close')
  wc.emit('render-process-gone')
  assert.equal(ended,true,'the channel is only closed')
  assert.equal(sent.length,3)
  assert.equal(events.at(-1).type,'closed')
})

test('Only allow the configured input levels and joint numbers', () => {
  assert.equal(validateCommand({op:'stop'}),true)
  for(const dir of ['left','right','forward','back','turn_left','turn_right','stop']){
    assert.equal(validateCommand({op:'pulse',dir,speed:0.06}),true)
  }
  assert.equal(validateCommand({op:'jog',arm:'right',joint:7,delta:-5}),true)
  assert.equal(validateCommand({op:'grip',arm:'left',delta:10}),true)
  for(const cmd of [null, {}, {op:'exec'}, {op:'pause'}, {op:'park_ack'},
    {op:'pulse',dir:'forward',speed:0.11}, {op:'pulse',dir:'stop',speed:NaN},
    {op:'jog',arm:'left',delta:1,joint:0},
    {op:'grip',arm:'both',delta:10}, {op:'grip',arm:'left',delta:100}])
    assert.equal(validateCommand(cmd),false)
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
  for(const name of ['guard','camera','model','measure']){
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
  const step={op:'step',dir:'forward',speed:.03,mm:10}
  const ee={op:'ee',axis:'y',mm:-5,speed_mm_s:7.5,arm:'right'}
  for(const c of [step, {...step,mm:300,dir:'right'},ee,{...ee,mm:200,axis:'z',arm:'left'}])
    assert.equal(validateCommand(c),true)
  for(const mm of [-200,-21,-1,1,20,21,199,200])assert.equal(validateCommand({...ee,mm}),true)
  for(const mm of [-201,0,1.2,201,'3'])assert.equal(validateCommand({...ee,mm}),false)
  for(const speed_mm_s of [7.5,15,30])assert.ok(validateCommand({...ee,speed_mm_s}))
  for(const speed_mm_s of [undefined,0,.03,-15,12,30.1,'30',true,null,NaN,Infinity])
    assert.equal(validateCommand({...ee,speed_mm_s}),false)
  for(const c of [{...step,mm:0},{...step,mm:301},{...step,mm:10.5},{...step,dir:'turn_left'},
    {...step,speed:.4},{...step,dir:'stop'},
    {...ee,axis:'roll'},{...ee,arm:'both'}])assert.equal(validateCommand(c),false)
})
test('Model download and guard both inline the same ECU-aware SDK selector',()=>{
  for(const entry of ['guard','model','measure']){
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

test('Do not start a model download while control is enabled',async()=>{
  let called=false
  const s=new RobotSession(()=>{},()=>{})
  s.stream={writable:true,write:()=>true}
  s.client.exec=(_,cb)=>{called=true;cb(new Error('unexpected download'))}
  s.enabled=true
  await assert.rejects(s.model(),/只读状态/)
  assert.equal(called,false)
})

function cameraProfile() {
  const identity = [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
  const stereo = identity.map(r=>r.slice())
  stereo[0][3]=.12
  const lens = {model:'opencv_pinhole_rational_8d',image_size:[640,480],
    K:[[400,0,320],[0,400,240],[0,0,1]],D:Array(8).fill(0)}
  const wrist = {model:'opencv_fisheye_equidistant_4d',image_size:[320,240],
    K:[[100,0,160],[0,100,120],[0,0,1]],D:[0,0,0,0]}
  return {
    intrinsics:{head_left:lens,head_right:lens,wrist_left:wrist,wrist_right:wrist},
    wrist_handeye:{wrist_left:{T_gripper_camera:identity},wrist_right:{T_gripper_camera:identity}},
    head_extrinsics:{head_left:{T_torso4_camera:identity},head_right:{T_torso4_camera:stereo}},
    head_stereo:{T_head_left_head_right:stereo,baseline_m:.12}
  }
}

test('Calibration follows robot profile precedence and includes only four-camera geometry',t=>{
  const {loadCalibration}=require('../desktop/config.cjs')
  const user=fs.mkdtempSync(path.join(os.tmpdir(),'r1-test-'))
  t.after(()=>fs.rmSync(user,{recursive:true}))
  const local=path.join(user,'configs','local')
  fs.mkdirSync(local,{recursive:true})
  const file=dir=>path.join(dir,'camera_calibration.json')
  const data=cameraProfile()
  data.intrinsics.head_left.result='private path'
  data.head_stereo.note='private note'
  data.wrist_handeye.wrist_left.source='private path'
  fs.writeFileSync(file(user),JSON.stringify(data))
  assert.deepEqual(loadCalibration(user,user),cameraProfile())
  fs.writeFileSync(path.join(local,'robot.json'),'{}')
  assert.equal(loadCalibration(user,user),null)
  fs.writeFileSync(file(local),'{')
  assert.equal(loadCalibration(user,user),null)
  fs.writeFileSync(file(local),JSON.stringify(data))
  assert.deepEqual(loadCalibration(user,user),cameraProfile())
  for (const markFailed of [
    c=>{c.status='provisional'},
    c=>{c.wrist_handeye.wrist_right.parent='left_gripper_link'},
    c=>{c.intrinsics.wrist_left.model='opencv_pinhole_rational_8d'},
    c=>{delete c.intrinsics.wrist_right},
    c=>{c.intrinsics.head_left.status='failed'},
    c=>{c.head_extrinsics.head_right.status='provisional'},
    c=>{c.head_stereo.baseline_gate_80_160mm=false}
  ]) {
    const invalid=cameraProfile()
    markFailed(invalid)
    fs.writeFileSync(file(local),JSON.stringify(invalid))
    assert.equal(loadCalibration(user,user),null)
  }
  data.intrinsics.head_right.D[1]={source:'not numeric'}
  fs.writeFileSync(file(local),JSON.stringify(data))
  assert.equal(loadCalibration(user,user),null)
})

function measureFixture(t) {
  const {PassThrough}=require('node:stream')
  const f=fixture(t)
  const sent=[],streams=[]
  f.s.client.exec=(cmd,cb)=>{
    const channel=new PassThrough()
    channel.stderr=new PassThrough()
    channel.write=b=>!!sent.push(JSON.parse(b))
    channel.close=()=>channel.emit('close')
    channel.reply=msg=>channel.emit('data',JSON.stringify(msg)+'\n')
    streams.push(channel)
    cb(null,channel)
  }
  const data={left:[.25,.15,.9],right:[.25,-.15,.9],jpeg:{head_left:'/9j/AAAA',head_right:'/9j/BBBB',wrist_left:'/9j/CCCC',wrist_right:'/9j/DDDD'},
    joints:{torso:[0,0,0,0],left:Array(7).fill(.1),right:Array(7).fill(-.1)}}
  t.after(()=>f.s.releaseSnapshot?.())
  return {...f,streams,data,requests:sent}
}

test('Read-only stereo uses a dedicated channel, one synchronized set, no motion commands and bounded pixels',async t=>{
  const {s,status,streams,data,requests,sent}=measureFixture(t)
  status(10,false)
  const ready=s.snapshot(cameraProfile(),crypto.randomUUID())
  streams[0].reply(data)
  const shot=await ready
  assert.deepEqual(shot.left,data.left)
  assert.deepEqual(shot.sizes.wrist_left,[320,240])
  assert.equal(shot.images.head_left,'data:image/jpeg;base64,'+data.jpeg.head_left)
  assert.equal(shot.images.wrist_right,'data:image/jpeg;base64,'+data.jpeg.wrist_right)
  for (const args of [['stale','head_left',0,0],[shot.id,'bad',0,0],[shot.id,'__proto__',1,1],
      [shot.id,'head_left',-1,0],[shot.id,'head_left',NaN,0],[shot.id,'wrist_right',0,240],
      [shot.id,'wrist_left',320,0],[shot.id,'head_right',640,0]]) {
    assert.ok((await s.measure(...args)).error)
  }
  const match=s.measure(shot.id,'head_right',315.5,205)
  assert.ok((await s.measure(shot.id,'head_right',1,2)).error)
  streams[0].reply({target:[.6,-.1,1]})
  assert.deepEqual(await match,{target:[.6,-.1,1]})
  const bad=s.measure(shot.id,'wrist_left',230,115)
  streams[0].reply({error:'纹理不足'})
  assert.deepEqual(await bad,{error:'纹理不足'})
  assert.deepEqual(requests,[cameraProfile(),['head_right',315.5,205],['wrist_left',230,115]])
  s.releaseSnapshot(shot.id)
  assert.ok((await s.measure(shot.id,'head_right',3,4)).error)
  assert.deepEqual(sent,[])
})

test('Snapshot channel is unavailable during control and invalidated before arming',async t=>{
  const {s,status,streams,sent}=measureFixture(t)
  const config=cameraProfile()
  assert.ok((await s.snapshot(config,crypto.randomUUID())).error)
  status(10,true)
  assert.ok((await s.snapshot(config,crypto.randomUUID())).error)
  status(20,false)
  assert.ok((await s.snapshot(null,crypto.randomUUID())).error)
  assert.equal(streams.length,0)
  const capture=s.snapshot(config,crypto.randomUUID())
  assert.ok(s.write({op:'arm'}))
  assert.ok((await capture).error)
  assert.ok((await s.snapshot(config,crypto.randomUUID())).error)
  assert.equal(streams.length,1)
  assert.deepEqual(sent,[{op:'arm'}])
})

test('Stale snapshot, malformed reply and timed out request cannot return a previous point',async t=>{
  t.mock.timers.enable({apis:['setTimeout']})
  const {s,status,streams,data}=measureFixture(t)
  status(10,false)
  clearTimeout(s.timer)
  const config=cameraProfile()
  const old=s.snapshot(config,crypto.randomUUID())
  streams[0].reply(data)
  const shot=await old
  const first=s.measure(shot.id,'head_right',300,230)
  const second=s.snapshot(config,crypto.randomUUID())
  streams[0].reply({target:[1,2,3]})
  assert.ok((await first).error)
  streams[1].reply(data)
  const next=await second
  assert.notEqual(next.id,shot.id)
  s.releaseSnapshot(shot.id)
  const point=s.measure(next.id,'head_left',25,35)
  streams[1].reply({target:[null,2,3]})
  assert.ok((await point).error)
  const pending=s.snapshot(config,crypto.randomUUID())
  t.mock.timers.tick(30000)
  assert.ok((await pending).error)
  const final=s.snapshot(config,crypto.randomUUID())
  streams[3].reply(data)
  const last=await final
  assert.ok(last.id)
  t.mock.timers.tick(120001)
  assert.ok((await s.measure(last.id,'wrist_right',200,100)).error)
})

test('Closing the view before the first frame cancels that capture only',async t=>{
  const {s,status,streams,data}=measureFixture(t)
  status(10,false)
  const id=crypto.randomUUID()
  const capture=s.snapshot(cameraProfile(),id)
  let closed=false
  streams[0].on('close',()=>{closed=true})
  s.releaseSnapshot(id)
  assert.equal(closed,true)
  assert.ok((await capture).error)
  const nextId=crypto.randomUUID()
  const next=s.snapshot(cameraProfile(),nextId)
  s.releaseSnapshot(id)
  streams[0].reply(data)
  streams[1].reply(data)
  assert.equal((await next).id,nextId)
})

test('A missing wrist or a closed session invalidates the entire snapshot',async t=>{
  const {s,status,streams,data}=measureFixture(t)
  status(10,false)
  const shot=s.snapshot(cameraProfile(),crypto.randomUUID())
  streams[0].reply({...data,jpeg:{...data.jpeg,wrist_right:null}})
  assert.ok((await shot).error)
  const pending=s.snapshot(cameraProfile(),crypto.randomUUID())
  s.close()
  assert.ok((await pending).error)
})

test('The grid returns only fresh independent previews, never a measurable snapshot',t=>{
  let now=0
  t.mock.method(performance,'now',()=>now)
  const {s,status,streams,requests,sent}=measureFixture(t)
  t.after(()=>s.cameraGrid(false))
  assert.deepEqual(s.cameraGrid(true),{})
  status(1,false)
  assert.deepEqual(s.cameraGrid('true'),{})
  assert.equal(streams.length,0)
  assert.deepEqual(s.cameraGrid(true),{})
  const ids=['head_left','head_right','wrist_left','wrist_right']
  assert.deepEqual(requests,ids.map(id=>({id,grid:true})))
  streams[0].emit('data','/9j/AA')
  streams[1].emit('data','not-jpeg\n')
  streams[2].emit('data','/9j/BBBB\n/9j/CCCC\n')
  s.camera('') // Delayed cleanup of the regular preview.
  assert.deepEqual(s.cameraGrid(true),{wrist_left:'data:image/jpeg;base64,/9j/CCCC'})
  now=900
  streams[0].emit('data','AA\n')
  now=1100
  assert.deepEqual(s.cameraGrid(true),{head_left:'data:image/jpeg;base64,/9j/AAAA'})
  assert.ok(s.measure('preview','head_left',50,60).error)
  assert.equal(streams.length,4)
  assert.deepEqual(sent,[])
  s.cameraGrid(false)
  assert.ok(streams.every(stream=>stream.writableEnded))
  streams[3].emit('data','/9j/DDDD\n')
  assert.deepEqual(s.cameraGrid(true),{})
  assert.equal(streams.length,8)
  assert.equal(s.camera('head_right'),null)
  assert.ok(streams.slice(4,8).every(stream=>stream.writableEnded))
  assert.deepEqual(requests[8],{id:'head_right'})
  streams[8].emit('data','/9j/EEEE\n')
  assert.equal(s.camera('head_right'),'data:image/jpeg;base64,/9j/EEEE')
  s.camera('')
})

test('Grid acquisition backs off on a failed view and cancels abandoned, late and armed channels',t=>{
  t.mock.timers.enable({apis:['setTimeout']})
  let now=0
  t.mock.method(performance,'now',()=>now)
  const {s,status,streams,sent}=measureFixture(t)
  status(1,false)
  clearTimeout(s.timer)
  s.cameraGrid(true)
  streams[1].emit('error',new Error('unavailable'))
  streams[2].emit('data','/9j/BBBB\n')
  now=450
  assert.deepEqual(s.cameraGrid(true),{wrist_left:'data:image/jpeg;base64,/9j/BBBB'})
  assert.equal(streams.length,4)
  now=4100
  s.cameraGrid(true)
  assert.equal(streams.length,5)
  t.mock.timers.tick(2601)
  assert.ok(streams.every(stream=>stream.writableEnded))
  const late=[]
  s.client.exec=(_,cb)=>late.push(cb)
  s.cameraGrid(true)
  assert.equal(late.length,4)
  assert.ok(s.write({op:'arm'}))
  const {PassThrough}=require('node:stream')
  for(const done of late){
    const channel=new PassThrough()
    done(null,channel)
    assert.ok(channel.writableEnded)
  }
  assert.deepEqual(s.cameraGrid(true),{})
  assert.equal(late.length,4)
  assert.deepEqual(sent,[{op:'arm'}])
})

test('A grid closes for measurement, enabled status and disconnect without changing motion',async t=>{
  const {s,status,streams,sent}=measureFixture(t)
  status(10,false)
  s.cameraGrid(true)
  const pending=s.snapshot(cameraProfile(),crypto.randomUUID())
  assert.ok(streams.slice(0,4).every(stream=>stream.writableEnded))
  assert.deepEqual(s.cameraGrid(true),{})
  assert.equal(streams.length,5)
  streams[4].reply({error:'无法同步'})
  assert.ok((await pending).error)
  s.cameraGrid(true)
  status(20,true)
  assert.equal(streams.length,9)
  assert.ok(streams.slice(5).every(stream=>stream.writableEnded))
  status(30,false)
  s.cameraGrid(true)
  s.close()
  assert.equal(streams.length,13)
  assert.ok(streams.slice(9).every(stream=>stream.writableEnded))
  assert.deepEqual(sent,[])
})
