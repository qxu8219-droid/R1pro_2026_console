import {useEffect,useLayoutEffect,useMemo,useRef,useState,type PointerEvent} from 'react'
import {LoaderCircle,MousePointer2} from 'lucide-react'
import type {Snapshot} from './protocol'
import type {DepthRequest} from './depth.worker'
import {depthAt,sampleDepth,sampleBoxSurface,MissingCentre,type DepthMap,type DepthSample,type GridPoint} from './depthSample'

export type DepthPick={sample:DepthSample,from:GridPoint,to?:GridPoint,byColor?:boolean}
type State={frame:Snapshot,map?:DepthMap,error?:string}
type Region={from:GridPoint,to:GridPoint}

// The depth job is isolated from point matching. A cancelled or superseded
// job can never populate another capture. Keep at most one finished map.
export function useDepth(frame:Snapshot|undefined,enabled:boolean){
  const [state,setState]=useState<State>()
  const current=state?.frame===frame?state:undefined
  useEffect(()=>{
    if(!frame){setState(undefined);return}
    if(state&&!current)setState(undefined)
    if(!enabled||current)return
    const owner=frame
    let worker:Worker|undefined,stopped=false
    function finish(result:{map?:DepthMap,error?:string}){
      if(stopped)return
      stopped=true
      worker?.terminate()
      setState({frame:owner,...result})
    }
    const fail=()=>finish({error:'深度图计算失败，请重新采集'})
    try{
      worker=new Worker(new URL('./depth.worker.ts',import.meta.url),{type:'module'})
      worker.onmessage=({data})=>finish(data)
      worker.onerror=fail
      worker.onmessageerror=fail
      const {lenses,images}=frame
      const request:DepthRequest=lenses?{demo:false,
        lenses:{head_left:lenses.head_left,head_right:lenses.head_right},
        images:{head_left:images.head_left,head_right:images.head_right}}:{demo:true}
      worker.postMessage(request)
    }catch{fail()}
    return ()=>{stopped=true;worker?.terminate()}
  },[frame,enabled,current])
  return current
}

// Fixed scale by default. Stretch only the colour ramp on request, never Z.
const fixed=[.2,.5,.8,1.2,1.8,2.4,3]
function contrast(values:Float32Array){
  const sorted=values.filter(v=>v>0&&Number.isFinite(v)).sort()
  if(!sorted.length)return fixed
  const low=sorted[Math.floor(sorted.length*.02)],high=sorted[Math.floor(sorted.length*.98)]
  const step=Math.max(.02,Math.ceil((high-low)/.06)/100)
  const start=Math.max(0,Math.floor(((high+low)/2-3*step)*100)/100)
  return fixed.map((_,i)=>Number((start+i*step).toFixed(2)))
}
const colors=[[185,28,58],[246,86,33],[254,202,64],[54,196,132],[0,166,205],[38,86,191],[71,38,145]]
const gradient='linear-gradient(to right,'+colors.map(c=>'rgb('+c.join(',')+')').join(',')+')'
function palette(stops:number[]){
  const rgb=new Uint8ClampedArray(3001*4)
  for(let i=0;i<=3000;i++){
    const z=i/1000
    let k=0
    while(k<stops.length-2&&z>stops[k+1])k++
    const t=Math.min(1,Math.max(0,(z-stops[k])/(stops[k+1]-stops[k])))
    for(let j=0;j<3;j++)rgb[4*i+j]=colors[k][j]+t*(colors[k+1][j]-colors[k][j])
    rgb[4*i+3]=255
  }
  return rgb
}
function raster(map:DepthMap,enhance:boolean,showEstimates:boolean){
  const stops=enhance?contrast(map.z):fixed
  const lut=palette(stops)
  const image=new ImageData(map.width,map.height)
  let valid=0,estimated=0
  for(let i=0;i<map.z.length;i++){
    const direct=map.z[i]>0
    const z=direct?map.z[i]:map.estimatedZ?.[i]??0
    if(!Number.isFinite(z)||z<=0)continue
    if(direct)valid++
    else{
      estimated++
      if(!showEstimates)continue
    }
    const k=4*Math.min(3000,Math.round(z*1000))
    const p=i*4
    for(let j=0;j<4;j++)image.data[p+j]=lut[k+j]
    // Use a fine diagonal hatch for estimates. Do not change the colour scale.
    if(!direct)image.data[p+3]=(i%map.width+Math.floor(i/map.width))%4===0?96:185
  }
  return {image,valid,estimated,stops}
}
const mm=(value:number)=>Math.round(value*1000)+' mm'

type Props={frame:Snapshot,state?:State,choice?:DepthPick,reference?:GridPoint,disabled:boolean,
  onPick:(pick:DepthPick)=>void,onError:(message:string)=>void}

export function DepthView({frame,state,choice,reference,disabled,onPick,onError}:Props){
  const [mode,setMode]=useState('叠加')
  const [enhance,setEnhance]=useState(false)
  const [showEstimates,setShowEstimates]=useState(true)
  const [hover,setHover]=useState<GridPoint>()
  const [drag,setDrag]=useState<Region>()
  const canvas=useRef<HTMLCanvasElement>(null)
  const photo=useRef<HTMLImageElement>(null)
  const map=state?.map
  const heat=useMemo(()=>map?raster(map,enhance,showEstimates):null,[map,enhance,showEstimates])
  useLayoutEffect(()=>{
    if(heat&&canvas.current)canvas.current.getContext('2d')?.putImageData(heat.image,0,0)
  },[heat])
  if(!map||!heat)return <div className="depth-loading" role="status">
    {state?.error||<><LoaderCircle className="spin"/>正在计算头部双目深度…</>}
  </div>
  const {width:w,height:h}=map
  const [iw,ih]=frame.sizes.head_left
  const probe=hover??reference
  const point=probe?depthAt(map,probe,showEstimates):null
  const percent=(count:number)=>(100*count/(w*h)).toFixed(1)+'%'
  function grid(e:PointerEvent<HTMLCanvasElement>):GridPoint{
    const r=e.currentTarget.getBoundingClientRect()
    return {x:Math.min(w-1,Math.max(0,Math.floor((e.clientX-r.x)*w/r.width))),
      y:Math.min(h-1,Math.max(0,Math.floor((e.clientY-r.y)*h/r.height)))}
  }
  function start(e:PointerEvent<HTMLCanvasElement>){
    if(disabled||!e.isPrimary||e.button!==0)return
    const from=grid(e)
    e.currentTarget.setPointerCapture(e.pointerId)
    setDrag({from,to:from})
  }
  function finish(e:PointerEvent<HTMLCanvasElement>){
    if(!drag||!map||!e.isPrimary)return
    setDrag(undefined)
    if(disabled)return
    const {from}=drag, end=grid(e)
    const to=Math.hypot(end.x-from.x,end.y-from.y)>3?end:undefined
    try{
      onPick({from,to,sample:sampleDepth(map,from,to)})
    }catch(error){
      const original=photo.current
      if(error instanceof MissingCentre && to && original?.naturalWidth){
        // Only a genuine hole may use colour to find a supported surface.
        // Sample the unmodified original, never the depth colours or overlay.
        const rgb=new OffscreenCanvas(w,h).getContext('2d')
        if(rgb){
          rgb.drawImage(original,0,0,w,h)
          try{
            const sample=sampleBoxSurface(map,from,to,rgb.getImageData(0,0,w,h).data)
            onPick({from,to,sample,byColor:true})
            return
          }catch(reason){error=reason}
        }
      }
      if(!to&&error instanceof MissingCentre&&depthAt(map,from,showEstimates)?.estimated)
        onError('此处仅有表面推算，请框住物品或点击附近有双目匹配的区域')
      else onError(error instanceof Error?error.message:'该区域无法估距')
    }
  }
  const region=drag??choice
  const hit=choice?.sample
  return <>
    <div className="vision-modes depth-controls">
      <div role="group" aria-label="深度显示">
        {['原图','叠加','纯深度'].map(label=><button key={label} aria-pressed={label===mode}
          onClick={()=>setMode(label)}>{label}</button>)}
      </div>
      <button className="depth-contrast" disabled={mode==='原图'||!heat.valid} aria-pressed={enhance}
        title="根据本帧有效深度重新分配颜色，读数保持不变" onClick={()=>setEnhance(!enhance)}>增强对比</button>
      {frame.lenses&&<button className="depth-contrast" aria-label="表面推算" aria-pressed={showEstimates}
        disabled={!heat.estimated} title="斜纹为附近同色表面的推算，仅供查看。测距只使用双目匹配点"
        onClick={()=>setShowEstimates(v=>!v)}>表面推算</button>}
      <span className="depth-coverage" title={`左目网格 ${w} × ${h}，比例按全画面计算`}>
        {frame.lenses?'双目':'模拟几何'} {percent(heat.valid)}
        {!!heat.estimated&&showEstimates&&<span> ＋ 推算 {percent(heat.estimated)}</span>}</span>
      <span className="push">{frame.lenses&&<time dateTime={new Date(frame.capturedAt).toISOString()}>
        {new Date(frame.capturedAt).toLocaleTimeString('zh-CN',{hour12:false})} 拍摄 · </time>}非实时</span>
    </div>
    <div className="depth-stage">
      <div className="depth-picture" style={{width:`min(100cqw, ${100*iw/ih}cqh)`,aspectRatio:`${iw}/${ih}`}}>
        <img ref={photo} className={mode==='叠加'?'depth-gray':''} alt="" src={frame.images.head_left} draggable={false} hidden={mode==='纯深度'}/>
        <canvas ref={canvas} role="img" aria-label="头部左目深度图" width={w} height={h}
          style={{opacity:mode==='原图'?0:mode==='叠加' ? .84 : 1}}
          onPointerDown={start} onPointerMove={e=>{
            const p=grid(e)
            setHover(p)
            if(drag&&e.isPrimary)setDrag({...drag,to:p})
          }}
          onPointerLeave={()=>setHover(undefined)} onPointerUp={finish}
          onPointerCancel={()=>setDrag(undefined)} onLostPointerCapture={()=>setDrag(undefined)}/>
        <svg aria-hidden="true" viewBox={`0 0 ${w} ${h}`} preserveAspectRatio="none">
          {!drag&&reference&&<circle className="comparison-point" cx={reference.x+.5} cy={reference.y+.5}
            r={w/50} fill="none" stroke="#e5b8ff" strokeWidth="2.5" strokeDasharray="5 3" vectorEffect="non-scaling-stroke"/>}
          {region?.to&&<rect className="depth-region" x={Math.min(region.from.x,region.to.x)}
            y={Math.min(region.from.y,region.to.y)} width={1+Math.abs(region.to.x-region.from.x)}
            height={1+Math.abs(region.to.y-region.from.y)} fill="#ffffff16" stroke="#fff" strokeWidth="2" vectorEffect="non-scaling-stroke"/>}
          {!drag&&hit&&<g transform={`translate(${hit.x+.5} ${hit.y+.5}) scale(${w/630})`} fill="none" stroke="#fff" strokeWidth="2">
            <circle r="10"/><path d="M-16 0H-4M4 0H16M0-16V-4M0 4V16"/><circle r="2.5" fill="#ff9822" stroke="#192237" strokeWidth="1"/>
          </g>}
        </svg>
      </div>
    </div>
    <div className="depth-key">
      {mode==='原图'?<span>原始左目画面　·　深度网格 {w} × {h}　·　切换到叠加或纯深度查看有效范围</span>:<>
      <b>深度 Z · m</b>
      <div className="depth-scale"><div style={{background:gradient}}/>
        <div>{heat.stops.map((v,i)=><span key={v} style={{left:100*i/(heat.stops.length-1)+'%'}}>
          {i===0?'≤':i===heat.stops.length-1?'≥':''}{v}</span>)}</div>
      </div>
      <span className="depth-legend">
        {showEstimates&&!!heat.estimated&&<><i className="hatch"/>推算　</>}
        <i/>{mode==='纯深度'?'无深度':'灰阶无深度'}</span></> }
    </div>
    <div className="depth-probe" role="status">
      <MousePointer2 size={15}/>{!heat.valid?'本帧没有可信深度，请检查双目标定或重新采集':!probe?'移动鼠标查看深度，点击取点或拖框选取物品表面':
        point?.estimated?<span><strong>表面推算</strong>　深度约 {mm(point.depth)}　直距约 {mm(point.range)}　仅供参考</span>:
        point?<span>{hover?'指针处':'紫圈处'}　光轴深度 Z <b>{mm(point.depth)}</b>　相机直距 <b>{mm(point.range)}</b></span>:
        (hover?'指针处无有效深度':'紫圈处无有效深度')}
    </div>
  </>
}
