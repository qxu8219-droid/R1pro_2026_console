// On a plane, rectified disparity is affine in image coordinates. Use
// independent, opposing pairs to predict it, with no extrapolation and no
// iterative propagation of estimates into the next hole.
function difference(a:Uint8Array,i:number,b:Uint8Array,j:number){
  return Math.max(Math.abs(a[3*i]-b[3*j]),Math.abs(a[3*i+1]-b[3*j+1]),Math.abs(a[3*i+2]-b[3*j+2]))
}

export function estimateSurfaces(d:Float32Array,left:Uint8Array,right:Uint8Array,
    lmask:Uint8Array,rmask:Uint8Array,w:number,h:number,minD:number,maxD:number){
  const inferred=new Float32Array(w*h),support=new Uint8Array(w*h)
  // Reserve occupied right pixels. A background match must not project
  // onto another, nearer surface in the other eye.
  const occupied=new Float32Array(w*h)
  for(let i=0;i<d.length;i++){
    if(!(d[i]>=minD&&d[i]<=maxD)||i%w<d[i]||!lmask[i])continue
    const q=i-Math.round(d[i])
    if(rmask[q])occupied[q]=Math.max(occupied[q],d[i])
  }

  // In each direction stop at the first colour edge or direct observation.
  // Search scales with resolution. A narrow region bounds its own support.
  const radius=Math.min(56,Math.max(8,Math.round(w*.12)))
  const directions=[1,w,w+1,w-1]
  const reach=new Int32Array(w*h*8)
  for(let k=0;k<8;k++){
    const step=directions[k>>1]*(k%2===0?1:-1)
    const order=step>0?-1:1,offset=k*w*h
    const limit=Math.floor(radius/(k>=4?Math.SQRT2:1))*Math.abs(step)
    for(let i=order>0?0:d.length-1;i>=0&&i<d.length;i+=order){
      if(!lmask[i]||d[i])continue
      const j=i+step
      if(!lmask[j]||Math.abs(j%w-i%w)>1)continue
      const p=d[j]?j:reach[offset+j]-1
      if(p<0||Math.abs(p-i)>limit||difference(left,i,left,j)>26||difference(left,i,left,p)>45)continue
      if(d[j]&&(!(d[j]>=minD&&d[j]<=maxD)||j%w<d[j]||!rmask[j-Math.round(d[j])]))continue
      reach[offset+i]=p+1
    }
  }

  const n=d.length
  // Similar colours can hide an occluder. Check the *extent* of a smooth
  // patch in the right eye as well as its colour at the predicted pixel.
  // A constant difference between exposures cancels in the two profiles.
  function profilesAgree(i:number,q:number,value:number){
    for(let k=0;k<8;k++){
      const end=reach[k*n+i]-1
      if(end<0)continue
      const step=directions[k>>1]*(k%2===0?1:-1)
      const length=(end-i)/step
      let failures=0
      for(let t=1;t<length;t++){
        const j=i+t*step
        const shift=Math.round(value+(d[end]-value)*t/length)
        const p=j-shift
        if(j%w<shift||!rmask[p])return false
        const a=difference(left,j,left,i),b=difference(right,p,right,q)
        if(Math.max(a,b)>Math.min(a,b)*2+4&&++failures>=2)return false
      }
    }
    return true
  }
  // Length of a flat patch along an epipolar row, in grid cells.
  function extent(a:Uint8Array,p:number,s:number,mask:Uint8Array){
    let n=0
    const max=Math.min(radius,s>0?w-1-p%w:p%w)
    while(n<max){
      const k=p+s*(n+1)
      if(!mask[k]||difference(a,p,a,k)>3)break
      n++
    }
    return n
  }
  for(let i=0;i<n;i++){
    if(!lmask[i]||d[i])continue
    let axis=0,pairs=0,low=Infinity,high=0,total=0,weights=0,minDisp=Infinity,maxDisp=0
    for(let k=0;k<4;k++){
      const a=reach[2*k*n+i]-1,b=reach[(2*k+1)*n+i]-1
      if(a>=0){minDisp=Math.min(minDisp,d[a]);maxDisp=Math.max(maxDisp,d[a])}
      if(b>=0){minDisp=Math.min(minDisp,d[b]);maxDisp=Math.max(maxDisp,d[b])}
      if(a<0||b<0)continue
      const span=(a-b)/directions[k]
      if(Math.abs(d[a]-d[b])>.4+span*.32)continue
      const estimate=d[a]+(d[b]-d[a])*(a-i)/(a-b)
      low=Math.min(low,estimate)
      high=Math.max(high,estimate)
      const weight=1/span
      total+=estimate*weight
      weights+=weight
      pairs++
      axis=k
    }
    if(!pairs||high-low>Math.max(.45,.022*low)||maxDisp-minDisp>Math.max(.85,.16*minDisp))continue
    const value=total/weights,q=i-Math.round(value)
    if(i%w<value||!rmask[q]||difference(left,i,right,q)>36)continue
    if(occupied[q]&&Math.abs(occupied[q]-value)>.8)continue
    // A tall, narrow patch can have only one supported direction. Require
    // the same interpolation on both neighbouring parallel lines as well
    // as comparable horizontal extents in both views.
    if(pairs===1){
      const normal=directions[axis^1]
      for(const j of [i-normal,i+normal]){
        if(!lmask[j]||Math.abs(j%w-i%w)>1||difference(left,i,left,j)>16)break
        const a=reach[2*axis*n+j]-1,b=reach[(2*axis+1)*n+j]-1
        if(a<0||b<0||Math.abs(d[a]-d[b])>Math.max(.75,.08*value))break
        const estimate=d[a]+(d[b]-d[a])*(a-j)/(a-b)
        if(Math.abs(estimate-value)>.35||j%w<estimate||!rmask[j-Math.round(estimate)])break
        pairs++
      }
      if(pairs!==3)continue
      const la=extent(left,i,-1,lmask),lb=extent(left,i,1,lmask)
      const ra=extent(right,q,-1,rmask),rb=extent(right,q,1,rmask)
      if(Math.max(la+lb,ra+rb)>=8&&Math.max(Math.abs(la-ra),Math.abs(lb-rb))>4)continue
    }
    if(!profilesAgree(i,q,value))continue
    // Catch discontinuities between the eight search rays as well.
    const x=i%w,y=Math.floor(i/w),tolerance=Math.max(.9,.12*value)
    let conflicts=0
    for(let v=Math.max(0,y-4);v<=Math.min(h-1,y+4)&&conflicts<3;v++)
      for(let u=Math.max(0,x-4);u<=Math.min(w-1,x+4);u++){
        const other=d[v*w+u]
        if(other&&Math.abs(other-value)>tolerance)conflicts++
      }
    if(conflicts>=3)continue
    inferred[i]=value
    support[i]=2*pairs
  }
  return {inferred,support}
}
