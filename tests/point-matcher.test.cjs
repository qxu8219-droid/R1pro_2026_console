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
  assert.throws(()=>new PointMatcher(l,images).feature({camera:'head_left',u:160,v:120}),/不一致/)
})

test('Automatic selection resolves a single repeatable feature in the two textured views only',()=>{
  const im=noise(), matcher=pair(im,shift(im,20))
  const found=matcher.feature()
  assert.deepEqual(found,matcher.feature())
  assert.deepEqual(found.marks.map(m=>m.camera),['head_left','head_right'])
  assert.ok(Math.abs(found.target[0]-1.3)<.005)
  const [left,right]=found.marks
  assert.ok(Math.hypot(left.u-160,left.v-120)<90)
  close([left.u-right.u,left.v-right.v],[20,0],.1)
  for(const {camera,u,v} of found.marks)close(matcher.project(camera,found.target),[u,v],.1)
  assert.equal(matcher.feature('head_right').marks[0].camera,'head_right')
  assert.throws(()=>matcher.feature('wrist_right'),'cannot switch sources when a camera is specified')
})

test('A precise seed stays put; a flat seed may snap to a verified nearby corner only',()=>{
  const im=noise()
  const exact={camera:'head_left',u:136.5,v:100}
  const precise=pair(im,shift(im,20)).feature(exact)
  assert.deepEqual(precise.marks[0],exact)
  const seed={camera:'head_left',u:160,v:120}
  // A dim but textured centre that already matches must stay on the feature.
  for(let y=-3;y<=3;y++)for(let x=-3;x<=3;x++)im[(120+y)*width+160+x]=x<0?99:111
  const dim=pair(im,shift(im,20))
  close(dim.point(seed.camera,seed.u,seed.v),[1.3,.06,.47],.005)
  assert.deepEqual(dim.feature(seed).marks[0],seed)
  // The centre is now flat, surrounded by distinctive details.
  for(let y=-3;y<=3;y++)for(let x=-3;x<=3;x++)im[(120+y)*width+160+x]=105
  const matcher=pair(im,shift(im,20))
  assert.throws(()=>matcher.point(seed.camera,seed.u,seed.v))
  const found=matcher.feature(seed)
  const from=found.marks[0]
  assert.equal(from.camera,seed.camera)
  const dist=Math.hypot(from.u-seed.u,from.v-seed.v)
  assert.ok(dist>0&&dist<=Math.ceil(width*.01))
  close([found.marks[1].u,found.marks[1].v],[from.u-20,from.v],.1)
  assert.ok(Math.abs(found.target[0]-1.3)<.005)
  for(let y=-24;y<=24;y++)for(let x=-24;x<=24;x++)im[(120+y)*width+160+x]=105
  assert.throws(()=>pair(im,shift(im,20)).feature(seed),'must not jump outside the search neighbourhood')
})

test('No feature is reported for flat, ambiguous or occluded detail, even if the background matches',()=>{
  const im=noise(), blank=new Uint8Array(im.length)
  const repeated=im.map((_,i)=>im[Math.floor(i/width)*width+i%12])
  for(const matcher of [pair(blank,blank),pair(im,blank),pair(repeated,shift(repeated,20))]){
    assert.throws(()=>matcher.feature())
    assert.throws(()=>matcher.feature({camera:'head_left',u:160,v:120}))
  }
  const right=shift(im,20)
  for(let y=-3;y<=3;y++)for(let x=-3;x<=3;x++)right[(120+y)*width+140+x]=0
  const matcher=pair(im,right)
  assert.throws(()=>matcher.feature({camera:'head_left',u:160,v:120}))
  for(const seed of [null,'__proto__',{camera:'head_left',u:-1,v:120},{camera:'head_left',u:160,v:NaN}]){
    assert.throws(()=>matcher.feature(seed))
  }
})

test('The feature can originate in a wrist, with no invented marks for unavailable views',()=>{
  const l=lenses(),target=[1.3,-.035,.51]
  const images=Object.fromEntries(ids.map(k=>[k,k.startsWith('wrist')?
    plane(l[k],target[0],target).pixels:new Uint8Array(width*height)]))
  const matcher=new PointMatcher(l,images)
  for(const seed of [undefined,'wrist_right']){
    const {target:xyz,marks}=matcher.feature(seed)
    assert.deepEqual(marks.map(m=>m.camera).sort(),['wrist_left','wrist_right'])
    if(seed)assert.equal(marks[0].camera,seed)
    assert.ok(Math.abs(xyz[0]-1.30)<.009)
    for(const p of marks)close(matcher.project(p.camera,xyz),[p.u,p.v],.1)
  }
})

test('Do not snap a flat click between foreground and background to an arbitrary depth',()=>{
  const l=lenses(),w=1920,h=256
  for(const name of ids){
    l[name].image_size=[w,h]
    l[name].K=[[400,0,960],[0,400,128],[0,0,1]]
  }
  const a=new Uint8Array(w*h).fill(116), b=a.slice(), values=noise()
  // Two clear details inside the local search circle, at 0.8 and 1.2 metres.
  let i=0
  for(const [x,d] of [[943,60],[977,40]])for(let y=123;y<=133;y++){
    for(let u=x-5;u<=x+5;u++)a[y*w+u]=b[y*w+u-d]=values[i++]
  }
  const matcher=pair(a,b,l)
  for(const [u,depth] of [[943,.9],[977,1.3]]){
    assert.ok(Math.abs(matcher.point('head_left',u,128)[0]-depth)<.01)
  }
  assert.throws(()=>matcher.feature({camera:'head_left',u:960,v:128}),/深度/)
})

function testRig(w,h,f){
  const l=lenses()
  for(const k of ids){
    l[k].image_size=[w,h]
    l[k].K=[[f,0,w/2],[0,f,h/2],[0,0,1]]
  }
  return l
}

test('A weaker shared corner survives stronger, non-corresponding candidates in other tiles',()=>{
  const w=960,h=768,l=testRig(w,h,500)
  const a=new Uint8Array(w*h).fill(128), b=a.slice()
  let seed=43
  const sign=()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)>>>31)?1:-1
  function block(x,y,contrast,shared){
    for(let v=y-24;v<=y+24;v++)for(let u=x-24;u<=x+24;u++){
      const p=sign()*contrast
      a[v*w+u]=128+p
      b[v*w+u-60]=128+(shared?p:sign()*contrast)
    }
  }
  for(let y=280;y<=460;y+=90)for(let x=390;x<=570;x+=90)block(x,y,100,false)
  block(720,520,23,true)
  const m=pair(a,b,l)
  const {target,marks:[first,second]}=m.feature()
  assert.ok(Math.hypot(first.u-720,first.v-520)<35)
  close([first.u-second.u,first.v-second.v],[60,0],.15)
  assert.ok(Math.abs(target[0]-1.1)<.004)
})

test('Small normal residuals in the head pair use image evidence in both directions',()=>{
  const w=640,h=480,l=testRig(w,h,400)
  let seed=43
  const random=Uint8Array.from({length:w*h},()=>{
    seed=(Math.imul(seed,1664525)+1013904223)>>>0
    return seed>>>24
  })
  const a=new Uint8Array(random.length), kernel=[1,4,6,4,1]
  for(let y=2;y<h-2;y++)for(let x=2;x<w-2;x++){
    let t=0
    for(let j=-2;j<=2;j++)for(let i=-2;i<=2;i++)
      t+=random[(y+j)*w+x+i]*kernel[i+2]*kernel[j+2]
    a[y*w+x]=Math.round(t/256)
  }
  function displaced(dy){
    const b=a.map((_,i)=>Math.round((a[i+40+Math.floor(dy)*w]+a[i+40+Math.ceil(dy)*w])/2))
    return pair(a,b,l)
  }
  for(const [camera,dy] of [['head_left',1.5],['head_right',-1]]){
    const m=displaced(dy),left=camera==='head_left'
    const {target,marks:[p,q]}=m.feature({camera,u:left?320:280,v:left?220:220-dy})
    close(target,[1.30,.06,.53],.01)
    close([p.u-q.u,p.v-q.v],left?[40,dy]:[-40,-dy],.25)
    for(const obs of [p,q])assert.ok(Math.hypot(...m.project(obs.camera,target).map((v,i)=>v-[obs.u,obs.v][i]))<=1.5)
  }
  assert.throws(()=>displaced(4).feature({camera:'head_left',u:320,v:220}))
})

test('The normal search must reject competing peaks at distinct disparities',()=>{
  const a=noise(), b=new Uint8Array(a.length)
  for(const [dx,dy] of [[20,0],[80,1]]){
    for(let y=90;y<151;y++)for(let x=130;x<191;x++)b[(y+dy)*width+x-dx]=a[y*width+x]
  }
  assert.throws(()=>pair(a,b).feature({camera:'head_left',u:160,v:120}),/相似|重复/)
})

test('No-corner frames provide a useful explanation',()=>{
  const blank=new Uint8Array(width*height)
  assert.throws(()=>pair(blank,blank).feature(),/纹理|角点/)
})

test('A horizontal surface viewed at a grazing angle matches despite nonconstant disparity',()=>{
  // Views point along base X. A plane 240 mm below both cameras has
  // disparity B / 0.24 * (v-cy), more than 20 pixels across a 41px patch.
  const left=noise(), right=left.map((_,i)=>{
    const u=i%width,v=Math.floor(i/width)
    const x=u+(v-120)*.5,j=v*width+Math.floor(x)
    return x>=0&&x<width-1?Math.round((left[j]+left[v*width+Math.ceil(x)])/2):0
  })
  const m=pair(left,right)
  for(const [camera,u] of [['head_left',160],['head_right',130]]){
    const result=m.feature({camera,u,v:180})
    close(result.target,[.90,.06,.23],.006)
    assert.equal(result.marks.length,2)
    close([result.marks[1].u,result.marks[1].v],[290-u,180],.15)
  }
})

test('A busy scene stops before starting another expensive candidate when time runs out',t=>{
  const a=noise(),m=pair(a,shift(a,20))
  let elapsed=0
  t.mock.method(performance,'now',()=>{elapsed+=1000;return elapsed})
  assert.throws(()=>m.feature(),/超时/)
})

test('A head click gives an epipolar guide only in the other head image, with no guessed depth',()=>{
  const {headGuide}=require('../src/pointMatcher.ts')
  const l=lenses()
  const guide=headGuide({camera:'head_left',u:180,v:110},l)
  assert.equal(guide.camera,'head_right')
  assert.ok(guide.segments.length>0)
  const p=guide.segments.flat()
  assert.ok(p.every(([u,v])=>u>=0&&u<180&&Math.abs(v-110)<1e-6))
  assert.ok(Math.min(...p.map(([x])=>x))<160 && Math.max(...p.map(([x])=>x))>160)
  const reverse=headGuide({camera:'head_right',u:160,v:110},l)
  assert.equal(reverse.camera,'head_left')
  assert.ok(reverse.segments.flat().every(([u])=>u>160))
  assert.equal(headGuide({camera:'wrist_left',u:150,v:130},l),null)
  assert.equal(headGuide({camera:'head_left',u:-1,v:100},l),null)
})

test('Two different plane models must not silently select incompatible depths',()=>{
  const left=noise(), click={camera:'head_left',u:160,v:180}
  function scene(horizontal,frontal){
    const right=left.map((_,i)=>{
      const u=i%width,v=Math.floor(i/width)
      if(frontal&&Math.abs(u-70)<=29)return left[i+90]
      if(horizontal&&Math.abs(u-130)<=29){
        const x=u+(v-120)*.5
        return Math.round((left[v*width+Math.floor(x)]+left[v*width+Math.ceil(x)])/2)
      }
      return 0
    })
    return pair(left,right).feature(click)
  }
  assert.ok(Math.abs(scene(true,false).target[0]-.9)<.006)
  assert.ok(Math.abs(scene(false,true).target[0]-.367)<.006)
  assert.throws(()=>scene(true,true),/相似|冲突|不一致/)
})
