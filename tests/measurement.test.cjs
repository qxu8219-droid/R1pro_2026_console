// The real SSH channel delivers one JSON line in many small packets.
const {test}=require('node:test')
const assert=require('node:assert/strict')
const {PassThrough}=require('node:stream')
const {Measurement,cameras}=require('../desktop/measurement.cjs')

function start(t){
  const stream=new PassThrough()
  stream.stderr=new PassThrough()
  stream.write=()=>true
  stream.close=()=>{}
  const intrinsics=Object.fromEntries(cameras.map(c=>[c,{image_size:[1920,1536]}]))
  const shot=new Measurement(crypto.randomUUID())
  t.after(()=>shot.close())
  const ready=shot.capture({exec:(cmd,cb)=>cb(null,stream)},'',{intrinsics})
  const send=line=>{
    for(let i=0;i<line.length;i+=32768)stream.emit('data',line.slice(i,i+32768))
  }
  return {shot,ready,send}
}

test('Large four-view line closes its channel as soon as the bundle is complete',async t=>{
  const {shot,ready,send}=start(t)
  const jpeg=Object.fromEntries(cameras.map((name,i)=>[name,'/9j/'+String(i).repeat(2*1024*1024-4)]))
  const zeros=n=>Array(n).fill(0)
  const poses=Object.fromEntries(cameras.map(c=>[c,[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]]))
  send(JSON.stringify({jpeg,cameras:poses,capturedAt:1720000000100,skewMs:4,left:zeros(3),right:zeros(3),joints:{gripLeft:0,gripRight:null,left:zeros(7),right:zeros(7),torso:zeros(4)}}))
  send('\n')
  const result=await ready
  for(const key of cameras)assert.equal(result.images[key],'data:image/jpeg;base64,'+jpeg[key])
  assert.ok(shot.closed)
  assert.equal(result.skewMs,4)
  assert.deepEqual(result.lenses.wrist_left.T_base_camera,poses.wrist_left)
})

test('An oversized fragmented reply is rejected with its cause, not a stale-frame error',async t=>{
  const {ready,send}=start(t)
  send('a'.repeat(17*1024*1024+1))
  assert.match((await ready).error,/过大/)
})
