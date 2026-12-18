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

test('Large four-view line and its following reply are framed independently',async t=>{
  const {shot,ready,send}=start(t)
  const jpeg=Object.fromEntries(cameras.map((name,i)=>[name,'/9j/'+String(i).repeat(2*1024*1024-4)]))
  const zeros=n=>Array(n).fill(0)
  send(JSON.stringify({jpeg,left:zeros(3),right:zeros(3),joints:{left:zeros(7),right:zeros(7),torso:zeros(4)}}))
  send('\n')
  const result=await ready
  for(const key of cameras)assert.equal(result.images[key],'data:image/jpeg;base64,'+jpeg[key])
  const click=shot.click('wrist_right',200,100)
  send('{"target":[0.4,')
  send('0.1,0.85]}\n')
  assert.deepEqual((await click).target,[.4,.1,.85])
})

test('An oversized fragmented reply is rejected with its cause, not a stale-frame error',async t=>{
  const {ready,send}=start(t)
  send('a'.repeat(17*1024*1024+1))
  assert.match((await ready).error,/过大/)
})
