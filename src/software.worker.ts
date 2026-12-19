// Orthographic software rasterizer for the same non-indexed triangle meshes
// used by the SDK and practice model. Inputs are local-to-pixel matrices with
// +Y down and +Z away from the viewer. No per-triangle DOM or Three objects.
export type Part={key:number,vertices?:Float32Array,matrix:number[],color:number}
export type Frame={width:number,height:number,parts:Part[]}

let geometry=new Map<number,Float32Array>()
let depth=new Float32Array()
function draw({width:w,height:h,parts}:Frame){
  const pixels=new Uint8ClampedArray(4*w*h)
  if(depth.length!==w*h)depth=new Float32Array(w*h)
  depth.fill(Infinity)
  const keep=new Map<number,Float32Array>()
  for(const {key,vertices,matrix:m,color} of parts){
    const p=vertices??keep.get(key)??geometry.get(key)!
    keep.set(key,p)
    const r=color>>16,g=color>>8&255,b=color&255
    for(let i=0;i<p.length;i+=9){
      const x=p[i],y=p[i+1],z=p[i+2]
      const ax=m[0]*x+m[4]*y+m[8]*z+m[12],ay=m[1]*x+m[5]*y+m[9]*z+m[13]
      const bx=m[0]*p[i+3]+m[4]*p[i+4]+m[8]*p[i+5]+m[12]
      const by=m[1]*p[i+3]+m[5]*p[i+4]+m[9]*p[i+5]+m[13]
      const cx=m[0]*p[i+6]+m[4]*p[i+7]+m[8]*p[i+8]+m[12]
      const cy=m[1]*p[i+6]+m[5]*p[i+7]+m[9]*p[i+8]+m[13]
      const ux=bx-ax,uy=by-ay,vx=cx-ax,vy=cy-ay
      const area=ux*vy-uy*vx
      if(area>=0)continue
      const x0=Math.max(0,Math.ceil(Math.min(ax,bx,cx))),x1=Math.min(w-1,Math.floor(Math.max(ax,bx,cx)))
      const y0=Math.max(0,Math.ceil(Math.min(ay,by,cy))),y1=Math.min(h-1,Math.floor(Math.max(ay,by,cy)))
      if(x0>x1||y0>y1)continue
      const az=m[2]*x+m[6]*y+m[10]*z+m[14]
      const uz=m[2]*p[i+3]+m[6]*p[i+4]+m[10]*p[i+5]+m[14]-az
      const vz=m[2]*p[i+6]+m[6]*p[i+7]+m[10]*p[i+8]+m[14]-az
      // Face normal and a soft key light above and left of the camera.
      const nx=uy*vz-uz*vy,ny=uz*vx-ux*vz
      const len=Math.sqrt(nx*nx+ny*ny+area*area)
      const light=.58+.61*Math.max(0,(-.48*nx-.65*ny-.58*area)/len)
      const gloss=30*Math.max(0,(-.26*nx-.36*ny-.89*area)/len)**24
      const red=r*light+gloss,green=g*light+gloss,blue=b*light+gloss
      for(let py=y0;py<=y1;py++)for(let px=x0;px<=x1;px++){
        const u=(px-ax)*vy-(py-ay)*vx,v=(py-ay)*ux-(px-ax)*uy
        if(u>0||v>0||u+v<area)continue
        const j=py*w+px,d=az+(u*uz+v*vz)/area
        if(d<0||d>=depth[j])continue
        depth[j]=d
        pixels[4*j]=red
        pixels[4*j+1]=green
        pixels[4*j+2]=blue
        pixels[4*j+3]=255
      }
    }
  }
  geometry=keep
  return new ImageData(pixels,w,h)
}

self.onmessage=({data}:MessageEvent<Frame|null>)=>{
  if(!data){geometry.clear();return}
  const image=draw(data)
  self.postMessage(image,{transfer:[image.data.buffer]})
}
