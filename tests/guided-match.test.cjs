const {test}=require('node:test')
const assert=require('node:assert/strict')
const {refineHeadPair}=require('../src/guidedMatch.ts')
const {triangulate}=require('../src/triangulate.ts')

// Rectified 120 mm rig, 400 px focal length, 1.2 m plane. The peer
// camera has a controllable vertical image shift independent of the model.
const w=640,h=480
const sizes={head_left:[w,h],head_right:[w,h]}
const origin=c=>c==='head_left'?0:.12
const geometry={
  ray(c,u,v){
    const d=[(u-320)/400,(v-240)/400,1]
    return {origin:[origin(c),0,0],direction:d.map(x=>x/Math.hypot(...d))}
  },
  project(c,[x,y,z]){return [320+400*(x-origin(c))/z,240+400*y/z]}
}
function texture(seed=42){
  const noise=Uint8Array.from({length:w*h},()=>{
    seed=(Math.imul(seed,1664525)+1013904223)>>>0
    return seed>>>24
  })
  // Mild optical blur to test fractional disparities.
  return noise.map((v,i)=>(v*4+2*(noise[i-1]+noise[i+1]+noise[i-w]+noise[i+w])+
    noise[i-1-w]+noise[i-1+w]+noise[i+1-w]+noise[i+1+w])/16)
}
function pair(a=texture(),dx=40,dy=0){
  const u=Math.floor(dx),v=Math.floor(-dy),du=dx-u,dv=-dy-v
  return {head_left:a,head_right:a.map((_,i)=>{
    const k=i+u+v*w
    const row=j=>a[j]*(1-du)+a[j+1]*du
    return 15+.85*((1-dv)*row(k)+dv*row(k+w))
  })}
}
const left={camera:'head_left',u:320,v:240}
const right={camera:'head_right',u:280,v:240}
const approx={camera:'head_right',u:286,v:237}
function refine(images,clicks=[left,approx]){
  return refineHeadPair(geometry,images,sizes,clicks)
}
test('Guided matching preserves the source and refines the peer in either camera order',()=>{
  const images=pair()
  for(const [source,peer,expected] of [[left,approx,right],[right,{...left,u:313,v:245},left]]){
    const result=refine(images,[source,peer])
    assert.deepEqual(result[0],source)
    assert.equal(result[1].camera,expected.camera)
    assert.ok(Math.hypot(result[1].u-expected.u,result[1].v-expected.v)<.2)
    assert.ok(Math.abs(triangulate(geometry,result)[2]-1.2)<.005)
  }
  assert.deepEqual(approx,{camera:'head_right',u:286,v:237})
})
test('A subpixel match can depart slightly from the ideal epipolar line',()=>{
  for(const dy of [-2,-1.25,.5,1.5,2]){
    const target=refine(pair(texture(),39.6,dy))[1]
    assert.ok(Math.hypot(target.u-280.4,target.v-240-dy)<.3,JSON.stringify(target))
  }
})
test('Flat or repeated texture, occlusion and mismatched hints fail closed',()=>{
  assert.throws(()=>refine(pair(new Uint8Array(w*h).fill(42))),/纹理/)
  const repeated=texture()
  for(let i=0;i<w*h;i++)repeated[i]=repeated[Math.floor(i/w)*w+i%7]
  assert.throws(()=>refine(pair(repeated),[left,right]),/重复|相似/)
  const hidden=pair()
  for(let y=238;y<=242;y++)for(let x=278;x<=282;x++)hidden.head_right[y*w+x]=30
  assert.throws(()=>refine(hidden))
  assert.throws(()=>refine(pair(texture(),40,6)))
  for(const shifted of [{...right,u:300},{...right,v:265},{...right,u:380}]){
    assert.throws(()=>refine(pair(),[left,shifted]))
  }
})
test('Do not refine invalid cameras, sizes, border pixels or coincident rays',()=>{
  const images=pair()
  for(const clicks of [[left],[left,left],[left,right,left],[left,{...right,camera:'wrist_right'}],
    [left,{...right,u:NaN}],[{...left,v:0},right],[left,{...right,u:320}]]){
    assert.throws(()=>refine(images,clicks))
  }
  assert.throws(()=>refine({...images,head_left:new Uint8Array(42)}))
})

test('Angled cameras with unequal focal lengths refine both image coordinates',()=>{
  const optics={
    head_left:{f:390,yaw:0,cx:320,cy:240},
    head_right:{f:438,yaw:-.035,cx:327,cy:236}
  }
  const rig={
    ray(c,u,v){
      const {f,yaw,cx,cy}=optics[c],a=Math.cos(yaw),b=Math.sin(yaw)
      const x=(u-cx)/f,y=(v-cy)/f
      const dir=[a*x+b,y,-b*x+a],n=Math.hypot(...dir)
      return {origin:[origin(c),0,0],direction:dir.map(t=>t/n)}
    },
    project(c,[X,Y,Z]){
      const {f,yaw,cx,cy}=optics[c],a=Math.cos(yaw),b=Math.sin(yaw)
      const x=X-origin(c),z=b*x+a*Z
      return [cx+f*(a*x-b*Z)/z,cy+f*Y/z]
    }
  }
  const a=texture()
  // Render a 1.2 m front-facing plane directly, without the matching code.
  const b=a.map((_,i)=>{
    const {yaw,cx,cy,f}=optics.head_right
    const u=(i%w-cx)/f,v=(Math.floor(i/w)-cy)/f
    const z=1.2/(Math.cos(yaw)-Math.sin(yaw)*u)
    const x=320+390*(.12+z*(Math.sin(yaw)+u*Math.cos(yaw)))/1.2
    const y=240+390*v*z/1.2
    const j=Math.floor(y)*w+Math.floor(x),dx=x%1,dy=y%1
    const row=k=>a[k]*(1-dx)+a[k+1]*dx
    return (1-dy)*row(j)+dy*row(j+w)
  })
  const world=[.24,-.18,1.2]
  const marks=['head_left','head_right'].map(camera=>{
    const [u,v]=rig.project(camera,world)
    return {camera,u,v}
  })
  for(const [p,q] of [marks,marks.slice().reverse()]){
    const actual=refineHeadPair(rig,{head_left:a,head_right:b},sizes,[p,{...q,u:q.u+6,v:q.v-5}])
    assert.ok(Math.hypot(actual[1].u-q.u,actual[1].v-q.v)<.4)
    const point=triangulate(rig,actual)
    assert.ok(Math.hypot(...point.map((x,i)=>x-world[i]))<.012)
  }
})

// A pitched head looking at a horizontal tabletop. Disparity changes linearly
// with row, so a constant-depth template cannot align the whole patch.
function pitched(sine,f=400){
  const c=Math.sqrt(1-sine*sine)
  return {
    ray(camera,u,v){
      const x=(u-320)/f,y=(v-240)/f,n=Math.hypot(x,y,1)
      return {origin:[origin(camera),0,0],direction:[x/n,(c-sine*y)/n,(-sine-c*y)/n]}
    },
    project(camera,[x,y,z]){
      const d=c*y-sine*z
      return [320+f*(x-origin(camera))/d,240+f*(-sine*y-c*z)/d]
    }
  }
}
function shear(image,width,x,y){
  const j=Math.floor(x),a=x-j,k=y*width+j
  return Math.round(image[k]*(1-a)+image[k+1]*a)
}

test('The horizontal-plane hypothesis recovers a pitched view of the tabletop',()=>{
  const a=texture(),sine=.2
  const slope=.12*Math.sqrt(1-sine*sine)/.24
  const b=a.map((_,i)=>{
    const y=Math.floor(i/w)
    return shear(a,w,i%w+40+(y-240)*slope,y)
  })
  const rig=pitched(sine)
  for(const [p,q] of [[left,right],[right,left]]){
    const result=refineHeadPair(rig,{head_left:a,head_right:b},sizes,[p,{...q,u:q.u+3,v:q.v-3}])
    assert.ok(Math.hypot(result[1].u-q.u,result[1].v-q.v)<.4)
    assert.ok(Math.abs(triangulate(rig,result)[2]+.24)<.004)
  }
})

test('Conflicting plane hypotheses must not silently select one of two targets',()=>{
  const width=1920, size={head_left:[width,h],head_right:[width,h]}
  const rect=new Uint8Array(width*h),a=texture()
  const b=new Uint8Array(rect.length)
  for(let y=200;y<280;y++){
    for(let x=0;x<640;x++)rect[y*width+x]=a[y*w+x]
    for(let x=169;x<271;x++){
      // Two co-visible copies of the same left feature: a strongly sheared
      // one near x=200, and a frontal one near x=240.
      const u=x<220?x+120+.4*(y-240):x+80
      b[y*width+x]=shear(rect,width,u,y)
    }
  }
  const rig=pitched(.3,800)
  assert.throws(()=>refineHeadPair(rig,{head_left:rect,head_right:b},size,[left,{...right,u:220}]),/不同深度/)
})

test('An off-axis close face may be perpendicular to the viewing ray',()=>{
  const a=texture(),u=580,v=400,z=.30,f=400
  const x=(u-320)/f,y=(v-240)/f,k=z*(1+x*x+y*y)
  // Normal (x,y,1) gives an affine disparity on the left image.
  const disparity=f*.12/z,sx=.12*x/k,sy=.12*y/k
  const b=a.map((_,i)=>{
    const row=Math.floor(i/w)
    return shear(a,w,u+(i%w-u+disparity+sy*(row-v))/(1-sx),row)
  })
  const [,p]=refine({head_left:a,head_right:b},[{...left,u,v},{...right,u:u-disparity+4,v:v-2}])
  assert.ok(Math.hypot(p.u-u+disparity,p.v-v)<.25)
})
