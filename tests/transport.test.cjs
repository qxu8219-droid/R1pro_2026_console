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

function parkedFixture(t) {
  const {PassThrough}=require('node:stream')
  const stream=new PassThrough(), sent=[], events=[]
  stream.stderr=new PassThrough()
  stream.write=b=>!!sent.push(JSON.parse(b))
  stream.end=b=>{if(b)stream.write(b)}
  let foreground=true
  const s=new RobotSession(msg=>events.push(msg),()=>{},fingerprint(Buffer.from('fake')),()=>foreground)
  s.client.connect=()=>{}
  s.client.exec=(_cmd,cb)=>cb(null,stream)
  s.start({host:'192.0.2.2',username:'test',password:'fake'})
  s.client.emit('ready')
  t.after(()=>clearTimeout(s.timer))
  function status(stamp, paused, enabled=true) {
    stream.emit('data',JSON.stringify({type:'status',stamp,enabled,data:{
      feedback:{},ros:{},state:{mode:enabled?'armed':'disarmed',control_paused:paused}
    }})+'\n')
  }
  return {s,status,sent,events,focus:value=>{foreground=value}}
}

test('A pause blocks queued work through a fresh foreground zero and confirmed resumption',t=>{
  const {s,status,sent,focus}=parkedFixture(t)
  const pulse=(stamp,dir='stop')=>s.write({op:'pulse',stamp,dir,speed:.03})
  status(10,false)
  assert.ok(pulse(10,'forward'))
  focus(false)
  assert.ok(s.write({op:'pause'}))
  assert.equal(s.write({op:'pause'}),false)
  status(11,false) // In-flight frame predating the pause.
  assert.equal(pulse(11),false)
  status(12,true)
  status(12,true)
  status(9,true)
  assert.equal(pulse(12),false)
  assert.deepEqual(sent.slice(1),[{op:'pause'},{op:'park_ack',stamp:12}])
  focus(true)
  assert.equal(pulse(12),false,'background status cannot resume a newly focused window')
  status(13,true)
  assert.equal(pulse(12),false)
  assert.equal(pulse(13,'forward'),false)
  assert.equal(s.write({op:'step',dir:'left',mm:40,speed:.03,stamp:13}),false)
  assert.equal(s.write({op:'arm',stamp:13}),false)
  assert.ok(pulse(13))
  assert.equal(pulse(13,'forward'),false)
  status(14,true)
  assert.ok(pulse(14))
  status(15,false)
  assert.equal(pulse(14,'forward'),false,'old movement cannot cross the resume barrier')
  assert.equal(s.write({op:'ee',arm:'right',axis:'z',mm:5,speed_mm_s:7.5,stamp:14}),false)
  assert.ok(pulse(15,'forward'))
  assert.deepEqual(sent.filter(c=>c.op==='park_ack').map(c=>c.stamp),[12,13,14])
  assert.deepEqual(sent.filter(c=>c.op==='pulse').map(c=>c.dir),['forward','stop','stop','forward'])
})

test('A foreground renderer one frame behind can resume with each paused stamp only once',t=>{
  const {s,status,sent}=parkedFixture(t)
  const pulse=(stamp,dir='stop')=>s.write({op:'pulse',stamp,dir,speed:.03})
  status(100,false)
  s.write({op:'pause'})
  status(200,true)
  for(let stamp=300;stamp<=800;stamp+=100) {
    status(stamp,true)
    assert.equal(pulse(stamp-50),false,'never observed this stamp')
    assert.equal(pulse(stamp-100,'forward'),false)
    assert.ok(pulse(stamp-100))
    assert.equal(pulse(stamp-100),false,'duplicate neutral')
  }
  assert.deepEqual(sent.filter(c=>c.op==='pulse').map(c=>c.stamp),[200,300,400,500,600,700])
  assert.equal(pulse(800,'left'),false)
  status(900,false)
  assert.equal(pulse(800,'left'),false)
  assert.ok(pulse(900,'left'))
})

test('Neutral recovery expires by local age and source time and never crosses a pause or focus change',t=>{
  let elapsed=0
  t.mock.method(performance,'now',()=>elapsed)
  const {s,status,focus}=parkedFixture(t)
  const zero=stamp=>s.write({op:'pulse',stamp,dir:'stop',speed:.03})
  status(100,true)
  elapsed+=301
  assert.equal(zero(100),false,'stale even with no newer status')
  status(200,true)
  status(501,true)
  assert.equal(zero(200),false,'delayed batch contains expired frames')
  status(502,true)
  assert.ok(zero(502))
  assert.equal(zero(501),false,'cannot regress after accepting a newer neutral')
  status(503,true)
  focus(false)
  assert.ok(s.write({op:'pause'}))
  status(504,true)
  focus(true)
  status(505,true)
  assert.equal(zero(503),false,'preceding pause')
  assert.equal(zero(504),false,'background frame')
  assert.ok(zero(505))
  status(506,true)
  focus(false)
  status(507,true)
  focus(true)
  assert.equal(zero(506),false,'lost focus before the renderer replied')
})

test('A second pause cancels a pending resume, and stop supersedes every pause',t=>{
  const {s,status,sent,focus}=parkedFixture(t)
  const zero=stamp=>s.write({op:'pulse',stamp,dir:'stop',speed:.03})
  status(200,false)
  status(210,true)
  assert.equal(validateCommand({op:'park_ack',stamp:210}),false)
  assert.equal(s.write({op:'park_ack',stamp:210}),false)
  assert.ok(zero(210))
  focus(false)
  assert.ok(s.write({op:'pause'}),'new loss of focus must cancel an in-flight resume')
  status(220,false)
  focus(true)
  assert.equal(zero(220),false)
  status(230,true)
  focus(false)
  assert.ok(s.write({op:'stop'}))
  assert.equal(s.write({op:'pause'}),false)
  status(240,true)
  focus(true)
  assert.equal(zero(240),false)
  assert.deepEqual(sent.map(c=>c.op),['park_ack','pulse','pause','park_ack','stop'])
  status(250,false,false)
  assert.equal(zero(240),false)
  assert.ok(s.write({op:'arm',stamp:250}))
})

test('Pause during arming cancels the lease, and disconnect while paused always stops',t=>{
  t.mock.timers.enable({apis:['setTimeout']})
  const {s,status,sent,focus}=parkedFixture(t)
  status(30,false,false)
  assert.ok(s.write({op:'arm',stamp:30}))
  focus(false)
  assert.ok(s.write({op:'pause'}))
  assert.deepEqual(sent.map(c=>c.op),['arm','stop'])
  status(31,false,false)
  assert.equal(s.write({op:'arm',stamp:31}),false)
  focus(true)
  assert.ok(s.write({op:'arm',stamp:31}))
  status(32,false)
  assert.ok(s.write({op:'pause'}))
  status(33,true)
  s.close()
  assert.deepEqual(sent.map(c=>c.op),['arm','stop','arm','pause','park_ack','stop'])
})

test('Main-process focus and lock gates never issue a resume or forward background motion',async t=>{
  // Run main.cjs against in-memory event emitters, without Electron, SSH or any device files.
  const {EventEmitter}=require('node:events')
  const {PassThrough}=require('node:stream')
  const {runInNewContext}=require('node:vm')
  const app=new EventEmitter(), ipcMain=new EventEmitter(), powerMonitor=new EventEmitter()
  const wc=new EventEmitter(), stream=new PassThrough(), events=[], sent=[]
  const noop=()=>{}
  Object.assign(app,{whenReady:async()=>{},isPackaged:true,getPath:()=>'/unused'})
  ipcMain.handle=noop
  powerMonitor.getSystemIdleState=()=> 'active'
  Object.assign(wc,{mainFrame:{},session:{setPermissionRequestHandler:noop},setWindowOpenHandler:noop,
    isDestroyed:()=>false,send:(_,event)=>events.push(event)})
  const win=Object.assign(new EventEmitter(),{webContents:wc,loadFile:noop,isDestroyed:()=>false,
    isFocused:()=>true,isVisible:()=>true,isMinimized:()=>false})
  const electron={app,ipcMain,powerMonitor,Menu:{setApplicationMenu:noop},BrowserWindow:class{constructor(){return win}}}
  stream.stderr=new PassThrough()
  stream.write=bytes=>!!sent.push(JSON.parse(bytes))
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
    './config.cjs':{loadRobotConfig:()=>({pin:fingerprint(Buffer.from('fake'))})}}
  runInNewContext(fs.readFileSync(path.join(__dirname,'../desktop/main.cjs'),'utf8'),
    {require:name=>modules[name],process:{platform:'linux'},__dirname})
  await new Promise(resolve=>setImmediate(resolve))
  const ipc=(name,data)=>ipcMain.emit(name,{sender:wc,senderFrame:wc.mainFrame},data)
  ipc('connect',{host:'192.0.2.2',username:'test',password:'fake'})
  t.after(()=>clearTimeout(session.timer))
  const status=(stamp,control_paused,enabled=true)=>stream.emit('data',JSON.stringify({
    type:'status',stamp,enabled,data:{feedback:{},ros:{},state:{mode:enabled?'armed':'disarmed',control_paused}}
  })+'\n')
  const drive=stamp=>ipc('command',{op:'pulse',stamp,dir:'forward',speed:.03})
  const neutral=stamp=>ipc('command',{op:'pulse',stamp,dir:'stop',speed:.03})
  status(1,false,false)
  ipc('command',{op:'arm',stamp:1})
  win.emit('blur')
  assert.equal(events.at(-1).code,'native_stop')
  status(2,false,false)
  ipc('command',{op:'arm',stamp:2})
  status(3,false)
  powerMonitor.emit('lock-screen')
  win.emit('hide')
  win.emit('minimize')
  assert.equal(events.at(-1).code,'native_pause')
  status(4,true)
  drive(4)
  neutral(4)
  powerMonitor.emit('unlock-screen')
  neutral(4)
  assert.deepEqual(sent.map(c=>c.op),['arm','stop','arm','pause','park_ack'])
  status(5,true)
  neutral(5)
  drive(5)
  status(6,false)
  drive(5)
  drive(6)
  assert.deepEqual(sent.slice(-3).map(c=>c.dir||c.op),['park_ack','stop','forward'])
  powerMonitor.getSystemIdleState=()=> 'locked'
  drive(6)
  status(7,false)
  assert.equal(sent.at(-1).op,'pause')
  wc.emit('before-input-event',{}, {type:'keyDown',key:'Escape'})
  assert.equal(sent.at(-1).op,'stop')
  assert.equal(sent.filter(c=>c.dir==='forward').length,1)
})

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
  const cmd={op:'ee',arm:'left',axis:'z',mm:5,speed_mm_s:7.5,stamp:1199}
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
  const ee={op:'ee',axis:'y',mm:-5,speed_mm_s:7.5,arm:'right',stamp:201}
  for(const c of [step, {...step,mm:300,dir:'right'},ee,{...ee,mm:200,axis:'z',arm:'left'}])
    assert.equal(validateCommand(c),true)
  for(const mm of [-200,-21,-1,1,20,21,199,200])assert.equal(validateCommand({...ee,mm}),true)
  for(const mm of [-201,0,1.2,201,'3'])assert.equal(validateCommand({...ee,mm}),false)
  for(const speed_mm_s of [7.5,15,30])assert.ok(validateCommand({...ee,speed_mm_s}))
  for(const speed_mm_s of [undefined,0,.03,-15,12,30.1,'30',true,null,NaN,Infinity])
    assert.equal(validateCommand({...ee,speed_mm_s}),false)
  for(const c of [{...step,mm:0},{...step,mm:301},{...step,mm:10.5},{...step,dir:'turn_left'},
    {...step,speed:.4},{...step,dir:'stop'},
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
