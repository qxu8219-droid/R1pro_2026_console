// Synthetic rectified intensity pairs. No renderer, recorded images or ROS.
const {test}=require('node:test')
const assert=require('node:assert/strict')
const {disparityMap}=require('../src/denseStereo.ts')

const w=176,h=100,n=w*h
const valid=()=>new Uint8Array(n).fill(1)
function noise(seed=17) {
  return Uint8Array.from({length:n},()=>{
    seed=(Math.imul(seed,1664525)+1013904223)>>>0
    return 20+(seed>>>24)*.8
  })
}
function shift(left,d){
  const right=noise(582)
  for(let y=0;y<h;y++)for(let x=0;x<w-d;x++)
    right[y*w+x]=left[y*w+x+d]
  return right
}
function region(map,x0,x1,y0=10,y1=h-10){
  const a=[]
  for(let y=y0;y<y1;y++)for(let x=x0;x<x1;x++)
    if(map[y*w+x])a.push(map[y*w+x])
  return a
}

test('Dense disparity is in left pixels and respects rectified support in both views',()=>{
  const left=noise(), right=shift(left,14).map(v=>Math.round(v*.88+12))
  const ml=valid(),mr=valid()
  for(let y=0;y<h;y++)for(let x=0;x<w;x++){
    if(x>=65&&x<=72)ml[y*w+x]=0
    if(x>=100&&x<=114)mr[y*w+x]=0
  }
  const map=disparityMap(left,right,ml,mr,w,h,4,30)
  assert.ok(map instanceof Float32Array)
  assert.equal(map.length,n)
  assert.ok(map.every(d=>Number.isFinite(d)&&(d===0||d>=4&&d<=30)))
  for(const [lo,hi] of [[28,54],[82,104],[139,160]]){
    const a=region(map,lo,hi)
    assert.ok(a.length>.95*(hi-lo)*80)
    assert.ok(a.every(d=>Math.abs(d-14)<.2))
  }
  assert.equal(region(map,0,8).length,0)
  assert.equal(region(map,65,73).length,0)
  assert.equal(region(map,115,128).length,0)
})

test('A tilted textured surface retains fractional disparities',()=>{
  // Ground truth d(x)=6+0.05x. Invert xR=xL-d(xL) to render each right pixel.
  const a=noise()
  const left=a.map((v,i)=>Math.round((v*4+a[i-1]+a[i+1]+a[i-w]+a[i+w])/8))
  const right=left.map((_,i)=>{
    const x=(i%w+6)/.95
    const k=i-i%w+Math.floor(x),f=x%1
    return x<w-1?Math.round((1-f)*left[k]+f*left[k+1]):0
  })
  const map=disparityMap(left,right,valid(),valid(),w,h,2,25)
  const errors=[]
  for(let y=8;y<h-8;y++)for(let x=30;x<160;x++){
    const value=map[y*w+x]
    if(value)errors.push(Math.abs(value-(6+.05*x)))
  }
  assert.ok(errors.length>.85*130*(h-16))
  errors.sort((a,b)=>a-b)
  assert.ok(errors[Math.floor(errors.length*.95)]<.35)
})

test('Two depths remain separated and hidden background is not filled across the edge',()=>{
  const left=noise(),right=shift(left,7),foreground=noise(123)
  for(let y=0;y<h;y++)for(let x=76;x<131;x++){
    left[y*w+x]=foreground[y*w+x]
    right[y*w+x-23]=left[y*w+x]
  }
  const map=disparityMap(left,right,valid(),valid(),w,h,3,35)
  for(const [lo,hi,d] of [[30,53,7],[83,125,23],[138,169,7]]){
    const a=region(map,lo,hi)
    assert.ok(a.length>.9*(hi-lo)*80)
    assert.ok(a.every(x=>Math.abs(x-d)<.2))
  }
  // Left pixels 60..75 map behind the foreground in the right camera.
  assert.equal(region(map,63,73).length,0)
})

test('Untextured, repeated and unrelated observations cannot become apparent depth',()=>{
  const a=noise(),flat=new Uint8Array(n).fill(110)
  const repeat=a.map((_,i)=>a[i-i%w+i%8])
  for(const [left,right] of [[flat,flat],[a,flat],[repeat,shift(repeat,9)],[a,noise(123)]]){
    const map=disparityMap(left,right,valid(),valid(),w,h,2,33)
    assert.equal(region(map,44,w-12).length,0)
  }
})

test('Invalid bounds and mismatched buffers fail before allocating a cost volume',()=>{
  const a=noise(),mask=valid()
  for (const [width,height,min,max] of [[0,h,2,12],[w,h,0,12],[w,h,20,4],[w,h,1,2.5],
      [w,h,2,w],[w,h+1,2,12],[4096,4096,1,4095]]){
    assert.throws(()=>disparityMap(a,a,mask,mask,width,height,min,max))
  }
  assert.throws(()=>disparityMap(a,a,mask,mask.slice(1),w,h,1,20))
})

test('Low-contrast texture can support depth, but flat or uncorrelated regions cannot',()=>{
  // Smooth painted surfaces can have real detail with only seven grey levels.
  // Require the detail to survive an exposure change in the other view.
  const faint=seed=>noise(seed).map(v=>110+Math.floor(v/32))
  const left=faint(31), mask=valid()
  const right=shift(left,14).map(v=>v+10)
  const good=region(disparityMap(left,right,mask,mask,w,h,2,33),44,w-12)
  assert.ok(good.length>.85*(w-12-44)*80,'correlated weak texture was lost')
  assert.ok(good.every(v=>Math.abs(v-14)<.25))
  assert.equal(region(disparityMap(left,faint(11),mask,mask,w,h,2,33),44,w-12).length,0)
})

test('Positive interval endpoints work in both directions and tiny supported islands are rejected',()=>{
  const a=noise(), mask=valid()
  for(const d of [3,29]){
    const b=shift(a,d)
    const map=disparityMap(a,b,mask,mask,w,h,3,29)
    assert.equal(map[50*w+103],d)
    assert.equal(map[50*w+12],d===3?3:0)
  }
  // A 9x9 valid square can support only 3x3 complete 7x7 neighbourhoods.
  const tiny=new Uint8Array(n)
  for(let y=45;y<54;y++)tiny.fill(1,y*w+104,y*w+113)
  assert.ok(!disparityMap(a,shift(a,7),tiny,mask,w,h,2,26).some(Boolean))
})
