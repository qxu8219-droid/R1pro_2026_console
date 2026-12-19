// Rectified stereo only: positive d means the matching pixel is at x-d in
// the right image. Zero is reserved for unsupported measurements.
const missing=0xffffffff
const channelTags=[0,0b001111,0b111100]
type Image={gray:Uint8Array,code:Uint32Array,radius:Uint8Array,planes?:Uint8Array[]}

function describe(gray:Uint8Array,mask:Uint8Array,w:number,h:number):Image {
  const code=new Uint32Array(w*h).fill(missing),radius=new Uint8Array(w*h)
  for(let y=3;y<h-3;y++)for(let x=3;x<w-3;x++){
    const p=y*w+x
    let sum=0,square=0,dx=0
    let ok=true
    for(let j=-3;j<=3&&ok;j++)for(let i=-3;i<=3;i++){
      const k=p+j*w+i
      if(!mask[k]){ok=false;break}
      if(Math.abs(i)>2||Math.abs(j)>2)continue
      const g=gray[k]
      sum+=g
      square+=g*g
      if(i>-2)dx+=Math.abs(g-gray[k-1])
    }
    // A horizontal edge alone does not constrain horizontal disparity.
    // Keep weak texture for correspondence, then verify it on the larger
    // 7x7 neighbourhood in both images before accepting any depth.
    const variance=(square-sum*sum/25)/25
    if(!ok||dx<8||variance<1.25)continue
    // A smaller footprint preserves strongly slanted or curved surfaces.
    radius[p]=variance<100?3:2
    // A 25-bit Census descriptor comparing intensities to the patch mean.
    let bits=0
    for(let j=-2;j<=2;j++)for(let i=-2;i<=2;i++)
      bits=(bits<<1)|Number(gray[p+j*w+i]*25>sum)
    code[p]=bits
  }
  return {gray,code,radius}
}

// Sparse 5x5 Census over a 9x9 footprint. Red-green and blue-green
// differences retain edges between materials of similar luminance.
// Always require horizontal detail at the centre itself, so a flat area
// cannot inherit the displacement of a distant textured edge.
function describeWide(gray:Uint8Array,rgb:Uint8Array,mask:Uint8Array,w:number,h:number,known:Float32Array):Image{
  const n=w*h,code=new Uint32Array(n).fill(missing),radius=new Uint8Array(n).fill(4)
  const red=new Uint8Array(n),blue=new Uint8Array(n)
  for(let i=0;i<n;i++){
    const k=3*i
    red[i]=(rgb[k]-rgb[k+1]+256)>>1
    blue[i]=(rgb[k+2]-rgb[k+1]+256)>>1
  }
  const planes=[gray,red,blue]
  for(let y=4;y<h-4;y++)for(let x=4;x<w-4;x++){
    const p=y*w+x
    if(known[p]&&known[p-1]&&known[p+1]&&known[p-w]&&known[p+w])continue
    let ok=true
    for(let j=-4;j<=4&&ok;j++)for(let i=-4;i<=4;i++){
      if(!mask[p+j*w+i]){ok=false;break}
    }
    if(!ok)continue
    let selected=-1,best=0,mean=0
    for(let c=0;c<planes.length;c++){
      const plane=planes[c]
      let dx=0
      for(let j=-1;j<=1;j++){
        const k=p+j*w
        dx+=Math.abs(plane[k-1]-plane[k])+Math.abs(plane[k]-plane[k+1])
      }
      if(dx<3)continue
      let sum=0,square=0
      for(let j=-4;j<=4;j+=2)for(let i=-4;i<=4;i+=2){
        const g=plane[p+j*w+i]
        sum+=g;square+=g*g
      }
      // JPEG chroma channels are typically subsampled and need a higher
      // noise floor. Do not select a channel on the strength of one outlier.
      const variance=(square-sum*sum/25)/25
      if(variance<(c?2:.3))continue
      const score=Math.min(variance,dx*dx)
      if(score>best){best=score;selected=c;mean=sum/25}
    }
    if(selected<0)continue
    const plane=planes[selected]
    // Four differing tag bits penalise an inconsistent winning channel
    // without changing the byte-sized bound on path aggregation costs.
    let bits=channelTags[selected]
    for(let j=-4;j<=4;j+=2)for(let i=-4;i<=4;i+=2)
      bits=(bits<<1)|Number(plane[p+j*w+i]>mean)
    code[p]=bits
  }
  return {gray,code,radius,planes}
}

// Census and normalised correlation remove offsets. Verify that the
// central 3x3 neighbourhoods also agree in colour, allowing small shifts
// in white balance and a larger difference in exposure between cameras.
function compatibleColour(a:Uint8Array[],b:Uint8Array[],p:number,q:number,w:number){
  for(let c=0;c<a.length;c++){
    let sum=0
    for(let j=-1;j<=1;j++)for(let i=-1;i<=1;i++){
      const k=j*w+i
      sum+=a[c][p+k]-b[c][q+k]
    }
    if(Math.abs(sum)>9*(c===0?45:16))return false
  }
  return true
}

// At an occlusion the largest edge in a wide patch can dominate its
// centre. Compare means of opposing 9x3 strips. Random high-contrast
// detail has high variance but no sustained change between the sides.
function crossesEdge(planes:Uint8Array[],p:number,w:number){
  for(let c=0;c<planes.length;c++){
    const plane=planes[c]
    let sx=0,sy=0,ex=0,ey=0,sum=0,square=0
    for(let j=-4;j<=4;j++)for(let i=-4;i<=4;i++){
      const v=plane[p+j*w+i]
      ex+=i===4?v:i===-4?-v:0
      ey+=j===4?v:j===-4?-v:0
      sx+=i>1?v:i< -1?-v:0
      sy+=j>1?v:j< -1?-v:0
      sum+=v;square+=v*v
    }
    const gap=Math.max(Math.abs(sx),Math.abs(sy),2*Math.abs(ex),2*Math.abs(ey))/27
    if(gap>(c===0?36:20)&&gap*gap>1.21*(square/81-(sum/81)**2))return true
  }
  return false
}

function popcount(x:number){
  x-=(x>>>1)&0x55555555
  x=(x&0x33333333)+((x>>>2)&0x33333333)
  return (((x+(x>>>4))&0x0f0f0f0f)*0x01010101)>>>24
}

// Aggregate four semi-global paths in two scans. Keep only one byte per
// pixel and disparity: the maximum sum is 4*(42+21)=252. The per-direction
// rows store normalized costs with a guard cell at either end.
function aggregate(a:Image,b:Image,w:number,h:number,min:number,num:number,
    direction:number,volume:Uint8Array){
  const stride=num+2
  const horizontal=new Uint8Array(stride), vertical=new Uint8Array(w*stride)
  const columnMin=new Uint8Array(w)
  const target=new Uint32Array(w+2*(min+num)).fill(missing)
  for(const step of [1,-1]){
    const x0=step===1?0:w-1,y0=step===1?0:h-1
    vertical.fill(0)
    columnMin.fill(0)
    for(let x=0;x<w;x++)vertical[x*stride+num+1]=255
    for(let y=y0;y>=0&&y<h;y+=step){
      target.set(b.code.subarray(y*w,(y+1)*w),min+num)
      horizontal.fill(0)
      horizontal[num+1]=255
      let rowMin=0
      for(let x=x0;x>=0&&x<w;x+=step){
        const p=y*w+x, descriptor=a.code[p]
        if(descriptor===missing)continue
        // Break paths crossing an invalid patch. At an intensity edge it
        // costs less to switch to a different surface.
        const px=p-step,py=p-step*w
        const edgeX=x===x0||a.code[px]===missing?0:Math.abs(a.gray[p]-a.gray[px])>20?9:21
        const edgeY=y===y0||a.code[py]===missing?0:Math.abs(a.gray[p]-a.gray[py])>20?9:21
        const colMin=columnMin[x]
        const base=x*stride
        let h0=255,v0=255,nextH=255,nextV=255
        let k=p*num,j=x+min+num+direction*min
        for(let d=1;d<=num;d++,k++,j+=direction){
          const peer=target[j]
          // Cap the intensity term so a brightness shift cannot dominate
          // the Census evidence in the two independently exposed cameras.
          const q=p+direction*(d-1+min)
          const cost=peer===missing?42:popcount(descriptor^peer)+Math.min(6,Math.abs(a.gray[p]-b.gray[q])>>>3)
          const h1=horizontal[d],v1=vertical[base+d]
          const hx=cost+Math.min(h1,h0+3,horizontal[d+1]+3,rowMin+edgeX)-rowMin
          const vy=cost+Math.min(v1,v0+3,vertical[base+d+1]+3,colMin+edgeY)-colMin
          horizontal[d]=hx
          vertical[base+d]=vy
          h0=h1
          v0=v1
          nextH=Math.min(nextH,hx)
          nextV=Math.min(nextV,vy)
          volume[k]=(step===1?0:volume[k])+hx+vy
        }
        rowMin=nextH
        columnMin[x]=nextV
      }
    }
  }
}

function correlation(a:Uint8Array,b:Uint8Array,w:number,from:number,to:number,r:number){
  let sa=0,sb=0,aa=0,bb=0,ab=0
  const n=(2*r+1)**2
  for(let j=-r;j<=r;j++)for(let i=-r;i<=r;i++){
    const k=j*w+i,x=a[from+k],y=b[to+k]
    sa+=x;sb+=y;aa+=x*x;bb+=y*y;ab+=x*y
  }
  return (n*ab-sa*sb)/Math.sqrt(Math.max(1,(n*aa-sa*sa)*(n*bb-sb*sb)))
}

function bestDisparities(a:Image,b:Image,w:number,h:number,min:number,num:number,
    direction:number,volume:Uint8Array){
  aggregate(a,b,w,h,min,num,direction,volume)
  const result=new Float32Array(w*h)
  for(let p=0;p<result.length;p++){
    if(a.code[p]===missing)continue
    const x=p%w
    const end=Math.min(num-1,(direction<0?x:w-1-x)-min-3)
    if(end<0)continue
    const offset=p*num
    let best=0
    for(let i=1;i<=end;i++)if(volume[offset+i]<volume[offset+best])best=i
    const score=volume[offset+best]
    const target=p+direction*(min+best)
    if(score>80||b.code[target]===missing)continue
    // Reject non-unique minima, including identical repeated descriptors
    // whose ties were broken only by a smoothness penalty at the border.
    let unique=true
    for(let i=0;i<=end;i++){
      if(Math.abs(i-best)<2)continue
      const other=p+direction*(min+i)
      if(volume[offset+i]<=score+Math.max(5,score*.15)||
         (b.code[other]===b.code[target]&&b.code[other-1]===b.code[target-1]&&
          b.code[other+1]===b.code[target+1])){
        unique=false
        break
      }
    }
    if(!unique)continue
    const radius=Math.max(a.radius[p],b.radius[target])
    const tag=a.code[p]>>>25,channel=channelTags.indexOf(tag)
    if(tag!==(b.code[target]>>>25))continue
    const left=a.planes?.[channel]??a.gray,right=b.planes?.[channel]??b.gray
    const centre=correlation(left,right,w,p,target,radius)
    if(centre<(a.planes ? .8 : .68))continue
    if(a.planes&&b.planes&&(!compatibleColour(a.planes,b.planes,p,target,w)||crossesEdge(a.planes,p,w)))continue
    // Refine the integer winner using image evidence, not a smoothed depth.
    let delta=0
    if(best>0&&best<end&&b.code[target-1]!==missing&&b.code[target+1]!==missing){
      const prev=correlation(left,right,w,p,target-direction,radius)
      const next=correlation(left,right,w,p,target+direction,radius)
      const curvature=2*centre-prev-next
      if(curvature<.01||Math.max(prev,next)>centre+.12)continue
      delta=Math.max(-.5,Math.min(.5,.5*(next-prev)/curvature))
    }
    result[p]=min+best+delta
  }
  return result
}

function rejectSpeckles(map:Float32Array,w:number){
  const visited=new Uint8Array(map.length),queue=new Uint32Array(map.length)
  const steps=[1,-1,w,-w]
  for(let p=0;p<map.length;p++){
    if(!map[p]||visited[p])continue
    visited[p]=1
    queue[0]=p
    let count=1
    for(let i=0;i<count;i++){
      const q=queue[i]
      // Only pixels inside the original three-pixel patch margin can be valid.
      for(const step of steps){
        const next=q+step
        if(!map[next]||visited[next]||Math.abs(map[next]-map[q])>1.25)continue
        visited[next]=1
        queue[count++]=next
      }
    }
    if(count<12)for(let i=0;i<count;i++)map[queue[i]]=0
  }
}

/** A left-view disparity map. Only independently matched, consistent
 * observations are returned. Invalid areas are never filled or extrapolated. */
export function disparityMap(left:Uint8Array,right:Uint8Array,validLeft:Uint8Array,validRight:Uint8Array,
    width:number,height:number,minD:number,maxD:number,leftRgb?:Uint8Array,rightRgb?:Uint8Array):Float32Array{
  const size=width*height,num=maxD-minD+1
  if(![width,height,minD,maxD].every(Number.isInteger)||width<5||height<5||
      width>4096||height>4096||minD<1||maxD<minD||maxD>=width||
      size>1024*1024||size*num>96*1024*1024||
      [left,right,validLeft,validRight].some(a=>!(a instanceof Uint8Array)||a.length!==size))
    throw Error('双目图像尺寸或视差范围无效')
  if((leftRgb!==undefined||rightRgb!==undefined)&&
      [leftRgb,rightRgb].some(a=>!(a instanceof Uint8Array)||a.length!==size*3))
    throw Error('双目彩色图像尺寸无效')
  const a=describe(left,validLeft,width,height),b=describe(right,validRight,width,height)
  const volume=new Uint8Array(size*num)
  const forward=bestDisparities(a,b,width,height,minD,num,-1,volume)
  const reverse=bestDisparities(b,a,width,height,minD,num,1,volume)
  for(let i=0;i<size;i++){
    const d=forward[i]
    if(!d)continue
    const back=reverse[i-Math.round(d)]
    if(!back||Math.abs(d-back)>1)forward[i]=0
  }
  rejectSpeckles(forward,width)
  if(leftRgb&&rightRgb){
    const occupied=new Float32Array(size)
    for(let i=0;i<size;i++)if(forward[i])occupied[i-Math.round(forward[i])]=forward[i]
    const l=describeWide(left,leftRgb,validLeft,width,height,forward)
    const r=describeWide(right,rightRgb,validRight,width,height,occupied)
    const extra=bestDisparities(l,r,width,height,minD,num,-1,volume)
    const back=bestDisparities(r,l,width,height,minD,num,1,volume)
    for(let i=0;i<size;i++){
      const d=extra[i]
      if(!d)continue
      const q=i-Math.round(d)
      if(!back[q]||Math.abs(d-back[q])>.75||
          (occupied[q]&&Math.abs(occupied[q]-d)>1)){extra[i]=0;continue}
      // Occluded strips can give a small, internally consistent cluster
      // contradicted by every original measurement in the wide footprint.
      let conflicts=0,agree=0
      const limit=Math.max(1.25,.12*d)
      for(let y=-4;y<=4;y++)for(let x=-4;x<=4;x++){
        const value=forward[i+y*width+x]
        if(!value)continue
        if(Math.abs(value-d)>limit)conflicts++
        else agree++
      }
      if(conflicts>=6&&!agree)extra[i]=0
    }
    rejectSpeckles(extra,width)
    for(let i=0;i<size;i++)if(!forward[i])forward[i]=extra[i]
  }
  return forward
}
