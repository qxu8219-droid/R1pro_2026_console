const {test}=require('node:test')
const assert=require('node:assert/strict')
const {createDemo}=require('../src/measurementDemo.ts')

const ids=['head_left','head_right','wrist_left','wrist_right']
const {point,width,height,images}=createDemo()

test('The four views see the same marked centre of the cylinder at 590, 0, 840 mm',()=>{
  assert.equal(new Set(Object.values(images)).size,4)
  for(const camera of ids){
    assert.match(images[camera],/^data:image\//)
    const xyz=point(camera,width/2,height/2)
    for(const [i,expected] of [.590,0,.840].entries())assert.ok(Math.abs(xyz[i]-expected)<1e-6)
  }
})

test('The off-axis blue marker maps to one physical location from all four angles',()=>{
  const pixels=[[241,281],[281,251],[129,367],[404,234]]
  ids.forEach((camera,index)=>{
    const [x,y,z]=point(camera,...pixels[index])
    assert.ok(Math.hypot(x-.694,y-.158,z-.865)<.001)
  })
})

test('Nearer solid surfaces hide the table and object faces have different depths',()=>{
  // Centre of the blue block, green block and an empty part of the work mat.
  for(const [u,v,z] of [[241,281,.865],[713,308,.82],[500,686,.73]]){
    assert.ok(Math.abs(point('head_left',u,v)[2]-z)<1e-6)
  }
  // Just below the cylinder lid the ray hits its vertical wall.
  const [x,y,z]=point('head_left',500,500)
  assert.ok(z>.73&&z<.84)
  assert.ok(Math.abs(Math.hypot(x-.59,y)-.065)<.0002)
})

test('Camera-specific picking rejects the background and out-of-image pixels',()=>{
  assert.notDeepEqual(point('wrist_left',500,500),point('wrist_right',500,500))
  for(const camera of ids){
    for(const [u,v] of [[0,0],[-1,400],[width,400],[320,height],[NaN,400],[320,Infinity]]){
      assert.equal(point(camera,u,v),null)
    }
  }
})

test('Automatic selection returns one reproducible visible marker with the requested source first',()=>{
  const demo=createDemo()
  const automatic=demo.feature()
  assert.deepEqual(automatic.target,[.59,0,.84])
  assert.deepEqual(demo.feature(),automatic)
  for(const camera of ids){
    const {target,marks}=demo.feature(camera)
    assert.deepEqual(target,automatic.target)
    assert.equal(marks[0].camera,camera)
    assert.deepEqual(new Set(marks.map(p=>p.camera)),new Set(ids))
    for(const p of marks)assert.ok(Math.hypot(p.u-500,p.v-400)<1e-6)
  }
})

test('An approximate click snaps to the blue marker, with different corresponding pixels per view',()=>{
  const demo=createDemo()
  const {target,marks}=demo.feature({camera:'head_left',u:247,v:285})
  assert.deepEqual(target,[.694,.158,.865])
  assert.equal(marks.length,4)
  const expected=[[241,281],[281,251],[129,367],[404,234]]
  for(const {camera,u,v} of marks){
    const [x,y]=expected[ids.indexOf(camera)]
    assert.ok(Math.hypot(x-u,y-v)<1)
  }
  const further={camera:'head_left',u:255,v:281}
  assert.deepEqual(demo.feature(further).target,demo.point('head_left',255,281))
})

test('Only reprojected surfaces visible along their own ray receive a marker',()=>{
  const demo=createDemo()
  const {target,marks}=demo.feature({camera:'head_left',u:20,v:420})
  assert.ok(Math.abs(target[2]-.73)<1e-6)
  const [x,y]=demo.project('wrist_right',target)
  assert.ok(demo.point('wrist_right',x,y)[2]>.73,'occluded by an object')
  assert.ok(demo.project('wrist_left',target)[0]<0,'outside left wrist image')
  assert.deepEqual(marks.map(p=>p.camera),['head_left','head_right'])
  for(const bad of [{camera:'head_left',u:100,v:260},{camera:'head_left',u:0,v:0},
      {camera:'head_left',u:NaN,v:10},'unknown'])assert.throws(()=>demo.feature(bad))
})

test('Depth is camera-axis Z; the Euclidean range at an off-axis pixel is longer',()=>{
  const {demoDepth}=require('../src/measurementDemo.ts')
  const map=demoDepth()
  const x=Math.floor(map.width/2),y=Math.floor(map.height/2),i=y*map.width+x
  assert.equal(map.z[0],0,'empty background must stay invalid')
  assert.ok(Math.abs(map.z[i]-Math.hypot(.59-.02,.06,.84-1.36))<.004)
  assert.ok(Math.abs(map.xyz[i*3+2]-.84)<.004)
  const j=Math.floor(.35*map.height)*map.width+Math.floor(.24*map.width)
  const point=map.xyz.slice(3*j,3*j+3)
  assert.ok(Math.abs(point[2]-.865)<.001)
  const distance=Math.hypot(...point.map((p,k)=>p-map.origin[k]))
  assert.ok(map.z[j]>.5 && distance-map.z[j]>.005)
})
