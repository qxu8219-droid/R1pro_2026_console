// Independent synthetic optics. The left optical axis points along base +X.
const {test}=require('node:test')
const assert=require('node:assert/strict')
const {Projection}=require('../src/pointMatcher.ts')
const {disparityMap}=require('../src/denseStereo.ts')
const {computeHeadDepth}=require('../src/depthGeometry.ts')

const w=320,h=240
function camera(y,yaw=0,f=200,k=0){
  const c=Math.cos(yaw),s=Math.sin(yaw)
  return {model:'opencv_pinhole_rational_8d',image_size:[w,h],
    K:[[f,0,160],[0,f,120],[0,0,1]],D:[k,0,0,0,0,0,0,0],
    T_base_camera:[[s,0,c,.25],[-c,0,s,y],[0,-1,0,.55],[0,0,0,1]]}
}
function centroid(image){
  let a=0,b=0,m=0
  for(let i=0;i<image.length;i++){
    a+=image[i]*(i%w);b+=image[i]*Math.floor(i/w);m+=image[i]
  }
  return [a/m,b/m]
}
const pair={head_left:camera(.22),head_right:camera(.1)}
const blank=()=>({head_left:new Uint8Array(w*h),head_right:new Uint8Array(w*h)})
const near=(x,y,eps=.00001)=>assert.ok(Math.abs(x-y)<eps,`${x} vs ${y}`)

test('RGB rectification shares pixel centres and masks with the direct grayscale pass',()=>{
  const rgb=blank()
  for(const name of Object.keys(rgb))rgb[name]=Uint8Array.from({length:w*h*3},(_,i)=>
    [i/3%w,Math.floor(i/3/w),name==='head_left'?150:210][i%3])
  computeHeadDepth(Projection,pair,blank(),(l,r,lm,rm,width,height,min,max,lc,rc)=>{
    const p=3*(30*width+47)
    assert.equal(lc?.length,width*height*3)
    assert.deepEqual([...lc.slice(p,p+3)],[95,61,150])
    assert.deepEqual([...rc.slice(p,p+3)],[95,61,210])
    assert.equal(lm[0],0)
    assert.equal(lc[2],0)
    return new Float32Array(width*height)
  },160,rgb)
  assert.throws(()=>computeHeadDepth(Projection,pair,blank(),disparityMap,160,blank()),/彩色/)
})

test('A hole on a supported plane has a separate camera Z and reconstructs on its own left ray',()=>{
  const rgb={head_left:new Uint8Array(w*h*3).fill(120),head_right:new Uint8Array(w*h*3).fill(120)}
  const p=140*w+220
  const map=computeHeadDepth(Projection,pair,blank(),()=>{
    const d=new Float32Array(w*h).fill(20)
    for(let y=-7;y<=7;y++)d.fill(0,p+y*w-8,p+y*w+9)
    return d
  },480,rgb)
  assert.equal(map.z[p],0)
  near(map.estimatedZ?.[p],1.2)
  assert.ok(map.estimatedSupport[p]>=4)
  assert.equal(map.estimatedZ[p-10],0)
  near(map.xyz[p*3],1.45)
  near(map.xyz[p*3+1],-.14)
  near(map.xyz[p*3+2],.43)
})

test('Rectified texture recovers axial Z and an off-axis point at original left-image coordinates',()=>{
  let seed=7
  const a=blank()
  a.head_left=a.head_left.map(()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed>>>24})
  a.head_right=a.head_left.map((_,i)=>a.head_left[i+20]||0)
  const map=computeHeadDepth(Projection,pair,a,disparityMap)
  assert.deepEqual([map.width,map.height],[w,h])
  assert.deepEqual(map.origin,[.25,.22,.55])
  // f*B/d = 200*.12/20 = 1.2 m. Pixel (220,140) lies 360 mm to
  // the right and 120 mm down from the beam in this camera frame.
  const p=140*w+220
  near(map.z[p],1.2,.01)
  near(map.xyz[3*p],1.45,.01)
  near(map.xyz[3*p+1],-.14,.005)
  near(map.xyz[3*p+2],.43,.005)
  assert.ok(map.z.filter(value=>value>0).length>.8*w*h)
  assert.equal(map.z[120*w+10],0,'outside binocular support')
})

test('Scaling uses output pixel centres and never fills a hole, invalid right pixel or unphysical depth',()=>{
  const map=computeHeadDepth(Projection,pair,blank(),(l,r,ml,mr,width,height,min,max)=>{
    assert.deepEqual([width,height],[160,120])
    assert.ok(min<=4 && max>=67)
    const d=new Float32Array(width*height).fill(10)
    d.set([0,NaN,Infinity,-2,3,80],60*width+40)
    mr[60*width+60]=0
    return d
  },160)
  for(const x of [40,41,42,43,44,45,70]){
    const i=60*160+x
    assert.equal(map.z[i],0,'unexpected depth at '+x)
    assert.deepEqual(Array.from(map.xyz.subarray(3*i,3*i+3)),[0,0,0])
  }
  const i=60*160+80
  near(map.z[i],1.2)
  near(map.xyz[3*i+1],.217)
  near(map.xyz[3*i+2],.547)
})

test('Independent distorted, yawed views align vertically and map back to the original left optical axis',()=>{
  const rig={head_left:camera(.22,-.05,190,.16),head_right:camera(.1,.05,185,.1)}
  // Render the ray through a pixel on a wall at base X=1.45. The two optical
  // axes converge, so raw image coordinates do not have parallel scanlines.
  function wall(lens,u,v){
    const [[s,,c],[,,,y]]=lens.T_base_camera
    const f=lens.K[0][0],dx=(u-160)/f,dy=(v-120)/f
    let m=1
    for(let i=0;i<25;i++)m=1/(1+lens.D[0]*m*m*(dx*dx+dy*dy))
    const z=1.2/(c+s*dx*m)
    return [y+z*(s-c*m*dx),.55-z*m*dy,z]
  }
  const images=blank()
  for(const [k,img] of Object.entries(images)){
    for(let i=0;i<img.length;i++){
      const [y,z]=wall(rig[k],i%w,Math.floor(i/w))
      img[i]=Math.round(250*Math.exp(-((y+.23)**2+(z-.22)**2)/.001))
    }
  }
  const result=computeHeadDepth(Projection,rig,images,(a,b)=>{
    const [x1,y1]=centroid(a), [x2,y2]=centroid(b)
    near(y1,y2,.12)
    assert.ok(x1-x2>10)
    return new Float32Array(a.length).fill(x1-x2)
  })
  for(const [x,y] of [[90,100],[160,120],[221,170]]){
    const i=y*w+x
    const [Y,Z,d]=wall(rig.head_left,x,y)
    near(result.z[i],d,.006)
    near(result.xyz[i*3],1.45,.006)
    near(result.xyz[i*3+1],Y,.006)
    near(result.xyz[i*3+2],Z,.006)
  }
})

test('Lens poles, invalid calibration and malformed arrays cannot silently generate depths',()=>{
  const rig=structuredClone(pair)
  for(const lens of Object.values(rig))lens.D[0]=lens.D[5]=-3
  const out=computeHeadDepth(Projection,rig,blank(),(a,b,m,n)=>{
    assert.ok(m.includes(0)&&n.includes(0))
    return new Float32Array(a.length).fill(20)
  })
  assert.equal(out.z[120*w+300],0)
  near(out.z[120*w+160],1.2)
  for(const bad of [{...pair,head_right:camera(.22)},{...pair,head_right:camera(.34)},
      {...pair,head_left:camera(.22,0,0)}]){
    assert.throws(()=>computeHeadDepth(Projection,bad,blank(),disparityMap))
  }
  assert.throws(()=>computeHeadDepth(Projection,pair,{...blank(),head_right:new Uint8Array(5)},disparityMap))
  assert.throws(()=>computeHeadDepth(Projection,pair,blank(),()=>new Float32Array(50)))
  assert.throws(()=>computeHeadDepth(Projection,pair,blank(),disparityMap,NaN))
})

test('A baseline with forward and vertical offsets still gives left-camera Z, not rectified Z',()=>{
  const rig=structuredClone(pair)
  const t=rig.head_right.T_base_camera
  t[0][3]+=.022
  t[2][3]+=.016
  // P=(1.45,-.14,.43) is at left pixel (220,140). The different camera
  // centres shift the native right-row coordinate by over three pixels.
  const images=blank()
  for(const [key,buf] of Object.entries(images)){
    const p=rig[key].T_base_camera
    const u=160+200*(p[1][3]+.14)/(1.45-p[0][3])
    const v=120+200*(p[2][3]-.43)/(1.45-p[0][3])
    for(let i=0;i<buf.length;i++){
      buf[i]=Math.round(250*Math.exp(-((i%w-u)**2+(Math.floor(i/w)-v)**2)/30))
    }
  }
  const out=computeHeadDepth(Projection,rig,images,(a,b)=>{
    const [x1,y1]=centroid(a),[x2,y2]=centroid(b)
    near(y1,y2,.1)
    return new Float32Array(a.length).fill(x1-x2)
  })
  const i=140*w+220
  near(out.z[i],1.2,.005)
  near(out.xyz[i*3],1.45,.005)
  near(out.xyz[i*3+1],-.14,.005)
  near(out.xyz[i*3+2],.43,.005)
})

test('Downsampling suppresses fine stripes that would alias into a false matching pattern',()=>{
  const images=blank()
  for(const im of Object.values(images))for(let i=0;i<im.length;i++)im[i]=i%w%6<3?10:230
  computeHeadDepth(Projection,pair,images,(a,b,ma,mb,width,height)=>{
    for(const view of [a,b]){
      const row=view.slice(20*width+10,20*width+70)
      assert.ok(row.every(v=>Math.abs(v-120)<10),'moiré survived the fourfold reduction')
    }
    return new Float32Array(width*height)
  },80)
})

// Keep true matches and inferred values independent even when an otherwise
// untextured, sloping surface is supported by surrounding measurements.
function holeScene({paint=()=>[104,112,126],peer=paint,d=x=>20+.07*(x-160),gap=(x,y)=>Math.abs(x-160)<12&&Math.abs(y-120)<12}={}){
  const colours={head_left:new Uint8Array(w*h*3),head_right:new Uint8Array(w*h*3)}
  const raw=new Float32Array(w*h)
  for(let i=0;i<w*h;i++){
    const x=i%w,y=Math.floor(i/w)
    colours.head_left.set(paint(x,y),3*i)
    colours.head_right.set(peer(x,y),3*i)
    if(!gap(x,y))raw[i]=d(x,y)
  }
  return computeHeadDepth(Projection,pair,blank(),()=>raw,480,colours)
}

test('Opposing support interpolates disparity across small and medium gaps with bounded reach',()=>{
  const map=holeScene()
  for(let x=153;x<=168;x++)near(map.estimatedZ[120*w+x],24/(20+.07*(x-160)),.002)
  assert.equal(holeScene({gap:(x,y)=>Math.abs(x-160)<75&&Math.abs(y-120)<75}).estimatedZ[120*w+160],0)
})

test('Surface estimates reject a colour island, missing side, occlusion and a step at constant colour',()=>{
  const blue=[40,130,200],red=[210,58,120]
  for(const scene of [
    {paint:(x,y)=>Math.abs(x-160)<8&&Math.abs(y-120)<8?blue:red},
    {peer:()=>red},
    {gap:(x,y)=>x+y>=275},
    {d:x=>x<160?15:25},
    {gap:()=>true},
    {d:x=>x===170?30:20,gap:(x,y)=>Math.abs(x-160)<9&&Math.abs(y-120)<9}
  ])assert.equal(holeScene(scene).estimatedZ[120*w+160],0)
})

test('A flat foreground cannot inherit a similarly coloured but textured background in the other eye',()=>{
  const patch=x=>[x,x,x]
  const paint=(x,y)=>Math.abs(x-160)<12&&Math.abs(y-120)<12?patch(159):patch(155+(x*9+y*3)%13-6)
  const peer=(x,y)=>paint(x+31,y)
  const map=holeScene({paint,peer,d:()=>20})
  assert.equal(map.estimatedZ[120*w+160],0)
})

test('A long smooth stripe needs independent support on both adjacent scanlines',()=>{
  const stripe=holeScene({gap:x=>Math.abs(x-160)<30,d:()=>20})
  const p=120*w+160
  near(stripe.estimatedZ[p],1.2)
  assert.equal(stripe.estimatedSupport[p],6)
  const thin=holeScene({gap:(x,y)=>Math.abs(x-160)<30||y!==120,d:()=>20})
  assert.equal(thin.estimatedZ[p],0)
})

test('Do not infer across a short masked right path or near a conflicting layer',()=>{
  const p=120*w+160
  const colour={head_left:new Uint8Array(w*h*3).fill(120),head_right:new Uint8Array(w*h*3).fill(120)}
  for(const mask of [true,false]){
    const map=computeHeadDepth(Projection,pair,blank(),(l,r,lm,rm)=>{
      const d=new Float32Array(w*h).fill(20)
      for(let y=-2;y<=2;y++)d.fill(0,p+y*w-2,p+y*w+3)
      if(mask){
        for(const step of [1,-1,w,-w,w-1,w+1,1-w,-1-w])rm[p-20+step]=0
      }else{
        // A nearby depth discontinuity just outside all eight search rays.
        for(const step of [w+3,2*w+3,w+4])d[p+step]=27
      }
      return d
    },480,colour)
    assert.equal(map.estimatedZ[p],0)
  }
})
