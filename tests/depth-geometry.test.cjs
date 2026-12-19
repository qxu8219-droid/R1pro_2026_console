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
