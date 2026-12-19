const {test}=require('node:test')
const assert=require('node:assert/strict')
const {depthAt,sampleDepth,sampleBoxSurface,MissingCentre}=require('../src/depthSample.ts')

// Synthetic metric samples. The camera points along +X, with its centre
// displaced from base_link. A range and an axial depth differ off axis.
const point=(x,y)=>({x,y})
function scene(w,h,metres){
  const z=new Float32Array(w*h), xyz=new Float32Array(w*h*3)
  const origin=[.25,-.125,.5]
  for(let y=0;y<h;y++)for(let x=0;x<w;x++){
    const i=y*w+x,d=metres(x,y)
    z[i]=d
    xyz.set([.25+d,-.125-(x-2)/128,.5-(y-2)/128],3*i)
  }
  return {width:w,height:h,z,xyz,origin}
}

test('Hover reports exact Z, base point and camera range in metres',()=>{
  const map=scene(9,6,()=>.75)
  assert.deepEqual(depthAt(map,point(6,2)),{
    x:6,y:2,target:[1,-.15625,.5],depth:.75,range:Math.hypot(.75,.03125),support:1
  })
  map.z[0]=0
  assert.equal(depthAt(map,point(0,0)),null,'hover cannot infer the missing sample')
  assert.equal(depthAt(map,point(1,0)).depth,.75,'a valid border sample is still measurable')
})

test('A reliable click stays on the selected pixel, including the image border',()=>{
  const map=scene(7,7,(x,y)=>x===3&&y===3?.7578125:.75)
  const hit=sampleDepth(map,point(3,3))
  assert.deepEqual(hit.target,[1.0078125,-.1328125,.4921875])
  assert.equal(hit.depth,.7578125)
  assert.ok(hit.support>=4)
  assert.equal(sampleDepth(map,point(0,0)).x,0)
  assert.equal(sampleDepth(map,point(6,6)).y,6)
})

test('An inferred depth is opt-in and cannot contribute to direct or box support',()=>{
  const map=scene(11,11,()=>.75)
  const centre=point(5,5),n=map.z.length
  const hit=depthAt(map,centre)
  map.estimatedZ=map.z.slice()
  map.estimatedSupport=new Uint8Array(n).fill(6)
  map.z.fill(0)
  assert.equal(depthAt(map,centre),null)
  assert.deepEqual(depthAt(map,centre,true),{...hit,estimated:true,support:6})
  assert.throws(()=>sampleDepth(map,point(0,0),point(10,10)),MissingCentre)
  map.estimatedSupport.fill(0)
  assert.equal(depthAt(map,centre,true),null)
  map.z[60]=.75
  assert.deepEqual(depthAt(map,centre,true),hit)
})

test('The centred cup wins over a much larger background, never averaging layers',()=>{
  const map=scene(25,23,(x,y)=>x>=10&&x<=14&&y>=8&&y<=14?.625:1.25)
  const a=point(2,1),b=point(22,21)
  const hit=sampleDepth(map,a,b)
  assert.deepEqual(hit,sampleDepth(map,b,a))
  assert.deepEqual(hit,{...depthAt(map,point(12,11)),support:35})
  assert.equal(hit.depth,.625)
  assert.equal(sampleDepth(map,point(11,10),point(13,12)).support,9,'never count samples outside the box')
})

test('A small hole can use an actual supported neighbour, never a fabricated coordinate',()=>{
  const map=scene(15,15,(x,y)=>x===7&&y===7?0:.75)
  for(const hit of [sampleDepth(map,point(7,7)),sampleDepth(map,point(2,2),point(12,12))]){
    assert.equal(Math.hypot(hit.x-7,hit.y-7),1)
    const exact=depthAt(map,hit)
    assert.ok(hit.support>1)
    assert.deepEqual(hit,{...exact,support:hit.support})
  }
  assert.equal(depthAt(map,point(7,7)),null,'sampling leaves invalid map pixels invalid')
})

test('A disconnected surface at the same depth cannot inflate support',()=>{
  const map=scene(13,9,(x)=>x===9?0:.625)
  assert.equal(sampleDepth(map,point(0,0),point(12,8)).support,9*9)
})

test('Depth boundaries, empty centres, isolated returns and one-sided holes are rejected',()=>{
  for(const metres of [
    x=>x<7?.65:1.5,
    x=>x<7?.65:x===7?0:1.5,
    ()=>0,
    (x,y)=>Math.abs(x-7)<=3&&Math.abs(y-7)<=3?0:1.5,
    (x,y)=>x===7&&y===7?.625:1.5,
    (x,y)=>x===7&&y>=7&&y<=8?.625:0,
    (x,y)=>x<7||x===7&&y!==7?1.5:0,
    (x,y)=>y>7||y===7&&x!==7?1.5:0,
    (x,y)=>x+y<=14&&(x!==7||y!==7)?1.5:0,
    x=>x>7?1.5:0
  ]){
    const map=scene(15,15,metres)
    assert.throws(()=>sampleDepth(map,point(7,7)),/深度|边界|范围|区域/)
    assert.throws(()=>sampleDepth(map,point(1,1),point(13,13)),/深度|边界|范围|区域/)
  }
})

test('Invalid coordinates, malformed maps and non-finite values never leak to XYZ or range',()=>{
  const map=scene(6,5,()=>.75)
  for(const p of [point(-1,0),point(6,1),point(4,5),point(.5,1),point(NaN,0),point(0,Infinity)]){
    assert.equal(depthAt(map,p),null)
    assert.throws(()=>sampleDepth(map,p))
    assert.throws(()=>sampleDepth(map,point(2,2),p))
  }
  for(const broken of [{...map,z:new Float32Array(3)},{...map,xyz:new Float32Array(4)},
    {...map,origin:[.5,NaN,1]},{...map,width:6.5}]){
    assert.equal(depthAt(broken,point(0,0)),null)
    assert.throws(()=>sampleDepth(broken,point(0,0)))
  }
  map.z[0]=Infinity
  map.z[1]=-.3
  map.xyz[7]=NaN
  for(let x=0;x<3;x++)assert.equal(depthAt(map,point(x,0)),null)
})

test('Background two pixels away does not erase a supported small object at the click',()=>{
  const map=scene(11,11,(x,y)=>Math.abs(x-5)<=1&&Math.abs(y-5)<=1?.625:1.5)
  for(const hit of [sampleDepth(map,point(5,5)),sampleDepth(map,point(0,0),point(10,10))]){
    assert.equal(hit.support,9)
    assert.equal(hit.depth,.625)
  }
})

test('A single streak of disparity and a disconnected spike are not a surface',()=>{
  const map=scene(9,9,(x,y)=>x===4||x===6&&y===4?.75:0)
  assert.throws(()=>sampleDepth(map,point(4,4)),/深度|表面/)
})

test('The box favours a measured point close to the surface median, not a depth spike',()=>{
  const map=scene(15,15,(x,y)=>x===7&&y===7?.765625:.75)
  const hit=sampleDepth(map,point(2,2),point(12,12))
  assert.equal(hit.depth,.75)
  assert.equal(hit.support,121)
  assert.deepEqual(hit.target,depthAt(map,hit).target)
})

// A centred blue cup with a large hole in its depth map. Measured points
// form sparse stripes inside the coloured face. The rim has mixed returns.
const cup=[20,105,223,255], wall=[185,190,196,255]
const a=point(1,1), b=point(25,25)
function cupScene(){
  const rgba=new Uint8ClampedArray(27*27*4)
  const map=scene(27,27,(x,y)=>{
    const r=Math.max(Math.abs(x-13),Math.abs(y-13))
    rgba.set(r<=8?cup:wall,(y*27+x)*4)
    if(r>8)return 1.25
    if(r===8)return x%2?.25:1.375
    return (x===8||x===18)&&y>=9&&y<=17?.75:0
  })
  return {map,rgba}
}

test('A colour-guided box finds real same-surface samples across an unmeasured cup centre',()=>{
  const {map,rgba}=cupScene()
  const saved=structuredClone(map)
  assert.throws(()=>sampleDepth(map,a,b))
  const hit=sampleBoxSurface(map,a,b,rgba)
  assert.deepEqual(hit,sampleBoxSurface(map,b,a,rgba))
  assert.deepEqual(hit,{...depthAt(map,hit),support:18})
  assert.equal(hit.depth,.75)
  assert.ok(hit.x===8||hit.x===18)
  assert.equal(depthAt(map,point(13,13)),null)
  assert.deepEqual(map,saved)
})

test('Box fallback cannot borrow disconnected same-colour background or isolated rim returns',()=>{
  const {map,rgba}=cupScene()
  for(let y=4;y<=22;y++)rgba.set(cup,(y*27+3)*4)
  assert.equal(sampleBoxSurface(map,a,b,rgba).support,18)
  for(let y=9;y<=17;y++)map.z[y*27+18]=0
  assert.throws(()=>sampleBoxSurface(map,a,b,rgba),'one-sided support')
  for(let y=9;y<=17;y++)map.z[y*27+8]=0
  assert.throws(()=>sampleBoxSurface(map,a,b,rgba),'rim depth only')
})

test('A diagonal strip on one side of a hole cannot support a colour-guided box',()=>{
  const {map,rgba}=cupScene()
  for(let y=6;y<=20;y++)for(let x=6;x<=20;x++)
    map.z[27*y+x]=x+y<21?.75:0
  assert.throws(()=>sampleBoxSurface(map,a,b,rgba))
})

test('No fallback on a valid or mixed centre, insufficient contrast or transparent colour',()=>{
  for(const modify of [
    (m,c)=>m.z[13*27+13]=.75,
    (m,c)=>{m.z[13*27+12]=.75;m.z[13*27+14]=1.25},
    (m,c)=>c.fill(255),
    (m,c)=>{for(let i=0;i<c.length;i+=4)if(c[i]===20)c.set([175,180,186,255],i)},
    (m,c)=>{for(let i=0;i<c.length;i+=4)if(c[i]===20)c[i+3]=140},
    (m,c)=>{for(let y=10;y<=16;y++)for(let x=10;x<=16;x++)c.set(wall,(y*27+x)*4)},
    (m,c)=>{for(let y=0;y<27;y++)for(let x=0;x<27;x++)if(c[(y*27+x)*4]===185)m.z[y*27+x]=.72}
  ]){
    const {map,rgba}=cupScene()
    modify(map,rgba)
    assert.throws(()=>sampleBoxSurface(map,a,b,rgba),/深度|表面|边界|背景|色差|透明/)
  }
})

test('Different depth layers, sparse outliers and missing colour do not produce a surface',()=>{
  const {map,rgba}=cupScene()
  assert.throws(()=>sampleBoxSurface(map,a,b,rgba.slice(4)))
  assert.throws(()=>sampleBoxSurface(map,point(-1,0),b,rgba))
  assert.throws(()=>sampleBoxSurface(map,a,a,rgba))
  for(let y=9;y<=17;y++)map.z[y*27+18]=1.125
  assert.throws(()=>sampleBoxSurface(map,a,b,rgba))
  for(let y=9;y<=17;y++)for(const x of [8,18])if(y!==10&&y!==16)map.z[y*27+x]=0
  assert.throws(()=>sampleBoxSurface(map,a,b,rgba))
})

test('A centre connected to the outside of the box may be a strip of background',()=>{
  const {map,rgba}=cupScene()
  // The two visible sides are distinct colours, but the centre continues
  // through a gap all the way to the top border.
  for(let y=1;y<=5;y++)for(let x=10;x<=16;x++){
    rgba.set(cup,(27*y+x)*4)
    map.z[27*y+x]=0
  }
  assert.throws(()=>sampleBoxSurface(map,a,b,rgba),/背景/)
})

test('Only an empty centre qualifies for box fallback, not a conflicted centre',()=>{
  assert.equal(typeof MissingCentre,'function')
  const empty=scene(15,15,()=>0)
  assert.throws(()=>sampleDepth(empty,point(1,1),point(13,13)),MissingCentre)
  const mixed=scene(15,15,x=>x<7?.65:1.5)
  assert.throws(()=>sampleDepth(mixed,point(1,1),point(13,13)),
    e=>e instanceof Error&&!(e instanceof MissingCentre))
})
