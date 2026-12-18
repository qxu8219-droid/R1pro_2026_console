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
    feedback:{chassis:{vx:0}},ros:{feedback_age_s:{}}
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
    './config.cjs':{loadRobotConfig:()=>({pin:fingerprint(Buffer.from('fake'))})}}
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

test('Do not start a model download while control is enabled',async()=>{
  let called=false
  const s=new RobotSession(()=>{},()=>{})
  s.stream={writable:true,write:()=>true}
  s.client.exec=(_,cb)=>{called=true;cb(new Error('unexpected download'))}
  s.enabled=true
  await assert.rejects(s.model(),/只读状态/)
  assert.equal(called,false)
})
