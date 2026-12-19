import * as THREE from 'three'
import type {Frame} from './software.worker'

type Overlay=(camera:THREE.Camera)=>void
function paint(ctx:CanvasRenderingContext2D,image:ImageData,screen:THREE.Matrix4){
  ctx.putImageData(image,0,0)
  ctx.save()
  ctx.globalCompositeOperation='destination-over'
  const m=screen.elements
  ctx.setTransform(m[0],m[1],m[8],m[9],m[12],m[13])
  ctx.lineWidth=.002
  ctx.strokeStyle='#a4b2c562'
  ctx.beginPath()
  for(let n=-25;n<=25;n++){
    ctx.moveTo(n/5,-5);ctx.lineTo(n/5,5)
    ctx.moveTo(-5,n/5);ctx.lineTo(5,n/5)
  }
  ctx.stroke()
  ctx.restore()
}

// The browser still handles compositing. CPU vertex projection, lighting and
// depth testing run in a dedicated worker, never in the control event loop.
export function softwareRenderer(fail:()=>void){
  const domElement=document.createElement('canvas')
  const ctx=domElement.getContext('2d')
  if(!ctx)throw Error('无法创建二维画布')
  const worker=new Worker(new URL('./software.worker.ts',import.meta.url),{type:'module'})
  let previous=new Set<number>()
  let pending:(()=>void)|undefined
  let latest:Overlay|undefined
  let busy=false,timer=0,next=0,stopped=false
  function schedule(){
    if(!pending||busy||timer||stopped)return
    timer=window.setTimeout(()=>{
      timer=0
      const draw=pending
      pending=undefined
      if(draw&&!document.hidden&&domElement.clientWidth&&domElement.clientHeight)draw()
    },Math.max(0,next-performance.now()))
  }
  function dispose(){
    stopped=true
    window.clearTimeout(timer)
    pending=undefined
    worker.terminate()
  }
  worker.onerror=worker.onmessageerror=()=>{dispose();fail()}

  function submit(scene:THREE.Scene,cam:THREE.OrthographicCamera){
    busy=true
    next=performance.now()+50
    scene.updateMatrixWorld()
    cam.updateMatrixWorld()
    const {width:w,height:h}=domElement
    // Map Three's NDC to pixel centres. Preserve the same scale in Z so
    // face normals can be reconstructed in the worker for flat shading.
    const distance=cam.projectionMatrix.elements[5]*(cam.far-cam.near)*h/4
    const screen=new THREE.Matrix4().set(w/2,0,0,(w-1)/2, 0,-h/2,0,(h-1)/2,
      0,0,distance,distance, 0,0,0,1).multiply(cam.projectionMatrix).multiply(cam.matrixWorldInverse)
    const frame:Frame={width:w,height:h,parts:[]}
    const project=latest
    // The user can orbit or select a different point while this frame is
    // being drawn. Apply the matching camera to the SVG only at paint time.
    const camera=project&&cam.clone()
    const seen=new Set<number>()
    scene.traverseVisible(obj=>{
      if(!(obj instanceof THREE.Mesh&&obj.material instanceof THREE.MeshStandardMaterial))return
      const mesh=obj.geometry,key=mesh.id
      // Structured cloning transfers a copy only on first appearance. The
      // originals remain in Three for bounds, model switches and disposal.
      const vertices=seen.has(key)||previous.has(key)?undefined:mesh.attributes.position.array
      frame.parts.push({key,vertices,matrix:screen.clone().multiply(obj.matrixWorld).elements,color:obj.material.color.getHex()})
      seen.add(key)
    })
    previous=seen
    worker.onmessage=({data}:MessageEvent<ImageData>)=>{
      busy=false
      if(ctx&&!stopped&&previous===seen&&latest===project&&w===domElement.width&&h===domElement.height){
        paint(ctx,data,screen)
        if(camera)project?.(camera)
      }
      schedule()
    }
    worker.postMessage(frame)
  }
  return {
    domElement,dispose,
    clearModel(){
      // Drop old SDK meshes and any in-flight frame even if disconnect
      // occurs while another tab hides the viewport.
      previous=new Set()
      pending=latest=undefined
      worker.postMessage(null)
      ctx.clearRect(0,0,domElement.width,domElement.height)
    },
    setSize(w:number,h:number){
      const scale=Math.min(2,Math.sqrt(1200000/(w*h)))
      domElement.width=Math.max(1,Math.round(w*scale))
      domElement.height=Math.max(1,Math.round(h*scale))
      domElement.style.width=w+'px'
      domElement.style.height=h+'px'
    },
    render(scene:THREE.Scene,cam:THREE.OrthographicCamera,project?:Overlay){
      // One active job + one latest pose, capped at 20 frames/s.
      latest=project
      pending=()=>submit(scene,cam)
      schedule()
    }
  }
}
