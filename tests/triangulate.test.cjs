const {test}=require('node:test')
const assert=require('node:assert/strict')
const {createDemo}=require('../src/measurementDemo.ts')
const {triangulate}=require('../src/triangulate.ts')

const demo=createDemo()
const ids=['head_left','head_right','wrist_left','wrist_right']
const views=ids.map((camera,i)=>{
  const [u,v]=[[241,281],[281,251],[129,367],[404,234]][i]
  return {camera,u,v}
})
test('Two to four manually selected rays agree on the same blue feature',()=>{
  for(const clicks of [views.slice(0,2),views.slice(1,4),views,views.slice(2)]){
    const [x,y,z]=triangulate(demo,clicks)
    assert.ok(Math.hypot(x-.694,y-.158,z-.865)<.004)
  }
})
test('One view, duplicate views, degenerate rays and mismatched points have no reliable range',()=>{
  for(const invalid of [[views[0]], [views[0],views[0]], [views[0],{...views[1],v:100}],
    [...views.slice(0,3),{...views[3],u:500,v:400}]]){
    assert.throws(()=>triangulate(demo,invalid))
  }
  const geometry={...demo,ray:()=>({origin:[0,0,0],direction:[0,0,1]})}
  assert.throws(()=>triangulate(geometry,views))
})
