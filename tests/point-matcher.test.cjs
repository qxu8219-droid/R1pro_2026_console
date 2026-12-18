// Only generated pixels and synthetic calibration. No live robot or clock.
const {test}=require('node:test')
const assert=require('node:assert/strict')
const {PointMatcher}=require('../src/pointMatcher.ts')

const ids=['head_left','head_right','wrist_left','wrist_right']
const width=320, height=240

// Yaw around base Z. Optical +Z faces base +X at yaw zero.
function lens(x,y,z,yaw,f,fish=false,d=0){
  const c=Math.cos(yaw),s=Math.sin(yaw)
  return {
    model:fish?'opencv_fisheye_equidistant_4d':'opencv_pinhole_rational_8d',
    K:[[f,0,160],[0,f,120],[0,0,1]],D:[d,...Array(fish?3:7).fill(0)],
    image_size:[width,height],T_base_camera:[[s,0,c,x],[-c,0,s,y],[0,-1,0,z],[0,0,0,1]]
  }
}
function lenses(){
  return {
    head_left:lens(.1,.06,.47,0,200),head_right:lens(.1,-.06,.47,0,200),
    wrist_left:lens(.3,.24,.34,-.13,172,true,.065),
    wrist_right:lens(.36,-.22,.39,.18,182,true,.05)
  }
}
function close(actual,expected,error=.003){
  assert.ok(Math.hypot(...actual.map((v,i)=>v-expected[i]))<error,JSON.stringify(actual))
}
function noise(){
  let seed=15
  return Uint8Array.from({length:width*height},()=>{
    seed=(Math.imul(seed,1664525)+1013904223)>>>0
    return seed>>>24
  })
}
function shift(image,dx,dy=0){
  return image.map((_,i)=>image[((Math.floor(i/width)+height+dy)%height)*width+(i+width+dx)%width])
}
function pair(a,b,l=lenses()){
  const blank=new Uint8Array(a.length)
  return new PointMatcher(l,{head_left:a,head_right:b,wrist_left:blank,wrist_right:blank})
}

test('A 20 px disparity at f=200 and B=120 mm gives 1.2 m in either direction',()=>{
  const im=noise(),matcher=pair(im,shift(im,20))
  close(matcher.point('head_left',180,110),[1.30,-.06,.53],.005)
  close(matcher.point('head_right',160,110),[1.30,-.06,.53],.005)
  close(matcher.point('head_left',136.5,100),[1.30,.201,.59],.005)
})

// Generate a plane without using the matcher's lens code. For these test
// lenses radial distortion is a monotone cubic; invert it by bisection.
function plane(l,depth,target){
  const {K,D,T_base_camera:T}=l
  const f=K[0][0],s=T[0][0],c=T[0][2]
  const x=T[0][3],y=T[1][3],z=T[2][3]
  const fish=D.length===4
  const image=noise()
  function texture(a,b){
    const u=160-115*a,v=120-115*(b-.47)
    const i=Math.floor(u),j=Math.floor(v),du=u-i,dv=v-j
    const row=k=>(1-du)*image[k*width+i]+du*image[k*width+i+1]
    return (1-dv)*row(j)+dv*row(j+1)
  }
  const pixels=image.map((_,i)=>{
    const a=(i%width-160)/f,b=(Math.floor(i/width)-120)/f,r=Math.hypot(a,b)
    let low=0,high=1.6
    for(let n=0;n<20;n++){
      const m=(low+high)*.5
      if(m*(1+D[0]*m*m)<r)low=m
      else high=m
    }
    const scale=r?(fish?Math.tan(low):low)/r:1
    const t=(depth-x)/(c+s*scale*a)
    return Math.round(texture(y+t*(s-c*scale*a),z-t*scale*b))
  })
  const [dx,dy,dz]=target.map((v,i)=>v-T[i][3])
  const u=(s*dx-c*dy)/(c*dx+s*dy),v=-dz/(c*dx+s*dy)
  const r=Math.hypot(u,v),a=fish?Math.atan(r):r
  const scale=r?f*a*(1+D[0]*a*a)/r:f
  return {pixels,click:[160+u*scale,120+v*scale]}
}

test('All four views can be queried repeatedly, including head to wrist and wrist to wrist',()=>{
  const l=lenses()
  l.head_left=lens(.1,.06,.47,0,210,false,.075)
  l.head_right=lens(.1,-.06,.47,.03,200,false,.06)
  const target=[1.3,-.035,.51]
  const frames=Object.fromEntries(ids.map(k=>[k,plane(l[k],target[0],target)]))
  for(const views of [ids,['head_left','wrist_right'],['head_right','wrist_left'],['wrist_left','wrist_right']]){
    const images=Object.fromEntries(ids.map(k=>[k,views.includes(k)?frames[k].pixels:new Uint8Array(width*height)]))
    const matcher=new PointMatcher(l,images)
    for(const k of views)close(matcher.point(k,...frames[k].click),target,.009)
  }
})

test('Missing texture, repeated patterns, impossible disparities and vertical mismatch are rejected',()=>{
  const a=noise(),blank=new Uint8Array(a.length)
  const repeat=a.map((_,i)=>a[Math.floor(i/width)*width+i%12])
  for(const [left,right] of [[blank,blank],[repeat,shift(repeat,20)],[a,a],
    [a,shift(a,3)],[a,shift(a,140)],[a,shift(a,-20)],[a,shift(a,20,4)]]){
    assert.throws(()=>pair(left,right).point('head_left',160,120))
  }
})

test('Do not apply background or isolated lookalike depth to a hidden feature',()=>{
  const a=noise(),b=shift(a,20)
  const occluded=b.slice(),lookalike=new Uint8Array(a.length),ambiguous=a.slice()
  for(let y=-20;y<=20;y++)for(let x=-20;x<=20;x++){
    const i=(y+120)*width+x+140
    if(Math.max(Math.abs(x),Math.abs(y))<=3)occluded[i]=100
    if(Math.max(Math.abs(x),Math.abs(y))<=11)lookalike[i]=b[i]
    ambiguous[i+70]=a[i+20]
  }
  for(const [left,right] of [[a,occluded],[a,lookalike],[ambiguous,b]]){
    assert.throws(()=>pair(left,right).point('head_left',160,120))
  }
})

test('Inconsistent lenses, bad pixels, image shape and reflected transforms fail closed',()=>{
  const a=noise(),b=shift(a,20),matcher=pair(a,b)
  for(const args of [['__proto__',120,120],['head_left',NaN,120],['head_left',0,120],['head_left',150,240],['head_left','130',120]]){
    assert.throws(()=>matcher.point(...args))
  }
  for(const mutate of [
    l=>l.head_left.K[0][0]=0,l=>l.head_right.D[2]=Infinity,
    l=>l.wrist_left.model=l.head_left.model,l=>l.wrist_right.D=[],
    l=>l.wrist_left.T_base_camera[3][1]=1,l=>l.head_left.T_base_camera[0][2]=-1,
    l=>l.head_right.T_base_camera[1][3]=.18,l=>l.head_right.image_size[0]=300,
    l=>l.wrist_left.T_base_camera[2][1]=null,
  ]){
    const l=lenses()
    mutate(l)
    assert.throws(()=>pair(a,b,l))
  }
  const l=lenses()
  l.head_left.D[0]=l.head_left.D[5]=-3
  assert.throws(()=>pair(a,b,l).point('head_left',290,120))
})

test('Manual rays and projections are calibrated even when the image has no texture',()=>{
  const l=lenses(),blank=new Uint8Array(width*height)
  const matcher=pair(blank,blank,l)
  close(matcher.ray('head_left',160,120).origin,[.1,.06,.47])
  close(matcher.ray('head_left',160,120).direction,[1,0,0])
  assert.deepEqual(matcher.project('head_right',[1.3,.06,.47]),[140,120])
  for(const camera of ids){
    const {origin,direction}=matcher.ray(camera,223.5,82.75)
    assert.ok(Math.abs(Math.hypot(...direction)-1)<1e-8)
    const uv=matcher.project(camera,origin.map((v,i)=>v+direction[i]*.84))
    close(uv,[223.5,82.75],.001)
  }
  assert.throws(()=>matcher.project('head_left',[-.3,.04,.41]))
  assert.throws(()=>matcher.ray('head_right',-1,30))
})

test('Conflicting valid pairs cannot be averaged to hide a depth spread over 20 mm',()=>{
  const l=lenses(),target=[1.3,.06,.47]
  const images=Object.fromEntries(ids.map((id,i)=>[id,plane(l[id],[1.30,1.3,1.35,1.26][i],target).pixels]))
  const query=subset=>new PointMatcher(l,subset).point('head_left',160,120)
  const blank=new Uint8Array(width*height)
  close(query({...images,wrist_right:blank,wrist_left:blank}),target,.006)
  for(const [id,x] of [['wrist_left',1.35],['wrist_right',1.26]]){
    close(query({head_left:images.head_left,head_right:blank,wrist_right:blank,wrist_left:blank,[id]:images[id]}),[x,.06,.47],.01)
  }
  assert.throws(()=>query(images),/不一致/)
})
