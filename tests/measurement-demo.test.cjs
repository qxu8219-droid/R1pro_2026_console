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
