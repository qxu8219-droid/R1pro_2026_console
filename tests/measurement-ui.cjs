// BrowserWindow without preload or SSH. Both the simulator and the injected
// read-only robot use synthetic inputs, including a minimal 22-joint model.
const assert = require('node:assert/strict')
const fs = require('node:fs')
const os = require('node:os')
const path = require('node:path')

if (process.versions.electron) {
  const {app, BrowserWindow} = require('electron')
  app.whenReady().then(() => {
    const win = new BrowserWindow({width:1050,height:710,webPreferences:{sandbox:true}})
    win.loadURL('about:blank')
  })
} else {
  main().catch(e => {console.error(e);process.exitCode = 1})
}

function fixture(status) {
  let accept, timer
  const calls = [], released = []
  const arm = side => Array.from({length:7}, (_,i) => side+'_arm_joint'+(i+1))
    .concat([side+'_gripper_finger_joint1',side+'_gripper_finger_joint2'])
  const names = [...arm('left'), ...arm('right'), ...[1,2,3,4].map(i=>'torso_joint'+i)]
  const urdf = '<robot><link name="base_link"><visual><geometry><mesh filename="test.STL"/></geometry></visual></link>'+
    names.map((name,i)=>'<link name="part'+i+'"/><joint name="'+name+'" type="'+
      (name.includes('finger')?'prismatic':'revolute')+'"><axis xyz="0 0 1"/><parent link="base_link"/>'+
      '<child link="part'+i+'"/></joint>').join('')+'</robot>'
  const mesh = new Uint8Array(134), view = new DataView(mesh.buffer)
  view.setUint32(80,1,true)
  ;[0,0,0, 0,.5,0, 0,0,.45].forEach((v,i)=>view.setFloat32(96+i*4,v,true))
  const send = () => accept({...structuredClone(status),stamp:++status.stamp})
  status.data.dry_run=false
  const f=status.data.feedback
  window.robot = {
    defaults:async()=>null,listen:fn=>{accept=fn;return ()=>{}},
    command:cmd=>calls.push(cmd),camera:async id=>{calls.push(id);return null},
    model:async()=>({urdf,meshes:{'test.STL':mesh}}),
    cameraGrid:async active=>{
      calls.push(active?'preview':'stop-preview')
      if(!active)return {}
      const canvas=document.createElement('canvas')
      return Object.fromEntries(['head_left','head_right','wrist_left','wrist_right'].map(k=>[k,canvas.toDataURL('image/jpeg')]))
    },
    snapshot:async id=>{
      calls.push('snapshot')
      if(window.fixture.error)return {error:window.fixture.error}
      const canvas=document.createElement('canvas')
      canvas.width=800;canvas.height=400
      const cameras=['head_left','head_right','wrist_left','wrist_right']
      // A textured plane at 1.2 m. Right image disparity = 400 * .12 / 1.2.
      const ctx=canvas.getContext('2d')
      const texture=ctx.createImageData(800,400)
      let seed=123
      for(let i=0;i<texture.data.length;i+=4){
        seed=(Math.imul(seed,1664525)+1013904223)>>>0
        texture.data.fill(seed>>>24,i,i+3)
        if(window.fixture.cup){
          // Blue face with texture only around a flat unmeasurable centre.
          const r=Math.hypot(i/4%800-400,Math.floor(i/3200)-200)
          const value=r>36?((seed>>>27)-16):0
          texture.data.set(r<78?[35+value,110+value,210+value]:[190,190,190],i)
        }
        texture.data[i+3]=255
      }
      const images={}, lenses={}
      for(const [index,name] of cameras.entries()){
        ctx.clearRect(0,0,800,400)
        if(index<2)ctx.putImageData(texture,-(window.fixture.cup?60:40)*index,0)
        images[name]=canvas.toDataURL('image/jpeg',.92)
        lenses[name]={model:index<2?'opencv_pinhole_rational_8d':'opencv_fisheye_equidistant_4d',
          image_size:[800,400],K:[[400,0,400],[0,400,200],[0,0,1]],D:Array(index<2?8:4).fill(0),
          T_base_camera:[[0,0,1,.05],[-1,0,0,.06-.12*index],[0,-1,0,.45],[0,0,0,1]]}
      }
      const sizes=Object.fromEntries(cameras.map(c=>[c,[800,400]]))
      const frame={id,images,sizes,lenses,capturedAt:Date.now(),skewMs:6.1,
        joints:{left:[...f.arm_left.pos],right:[...f.arm_right.pos],torso:[...status.torso],
          gripLeft:40,gripRight:window.fixture.missingGrip?null:35},
        left:[.4,.3,1],right:[.3,-.1,.7]}
      if (window.fixture.delay) return new Promise(resolve=>{
        window.fixture.pending={id,finish:()=>resolve(frame)}
      })
      return frame
    },
    releaseSnapshot:id=>released.push(id),
  }
  window.fixture={calls,released,status,pause(){clearInterval(timer)},start(){send();timer=setInterval(send,80)},
    end(){clearInterval(timer);accept({type:'closed',reason:''})}}
}

async function main() {
  const {_electron:electron}=require('playwright-core')
  const profile=fs.mkdtempSync(path.join(os.tmpdir(),'r1-measure-'))
  const app=await electron.launch({executablePath:require('electron'),args:[
    __filename,'--user-data-dir='+profile,'--enable-unsafe-swiftshader',
  ]})
  try {
    const page=await app.firstWindow()
    const errors=[]
    page.on('pageerror',e=>errors.push(e.message))
    page.setDefaultTimeout(6500)
    await page.clock.install({time:new Date()})
    await page.addInitScript(fixture,require('../src/protocol.ts').simulated())
    await page.goto(require('node:url').pathToFileURL(path.resolve(__dirname,'../dist/index.html')).href)
    const click=name=>page.getByRole('button',{name,exact:true}).click()
    const camera=name=>page.getByRole('img',{name:name+'测量快照',exact:true})
    const result=page.locator('.point-coordinates strong')
    const distances=page.locator('.point-distance strong')
    const marker=page.locator('.point-marker')
    const overlay=page.getByRole('img',{name:'目标点与左右夹爪测距线'})
    const values=async locator=>(await locator.allTextContents()).map(Number)
    await page.getByRole('button',{name:'模拟练习'}).waitFor({timeout:30000})
    await click('模拟练习')
    await click('视觉测量')
    const tiles=page.locator('.vision-grid img')
    await tiles.last().waitFor()
    assert.equal(await tiles.count(),4)
    const boxes=await tiles.evaluateAll(all=>all.map(e=>e.getBoundingClientRect().toJSON()))
    assert.equal(boxes[0].y,boxes[1].y)
    assert.equal(boxes[0].x,boxes[2].x)
    assert.ok(boxes[0].right<=boxes[1].x && boxes[0].bottom<=boxes[2].y)
    assert.ok(await page.evaluate(()=>document.querySelector('main').scrollWidth<=document.querySelector('main').clientWidth))
    const depthCanvas=page.getByRole('img',{name:'头部左目深度图'})
    await click('深度图')
    await depthCanvas.waitFor({timeout:15000})
    const cameraValues=page.locator('.camera-depth strong')
    const centre=await depthCanvas.boundingBox()
    await depthCanvas.click()
    await overlay.waitFor()
    assert.ok((await values(cameraValues)).every(x=>Math.abs(x-774)<5))
    assert.ok((await values(distances)).every(x=>Math.abs(x-361)<6))
    assert.equal(await cameraValues.count(),2)
    await click('原图')
    const cx=centre.x+centre.width/2,cy=centre.y+centre.height/2
    await page.mouse.move(cx-23,cy-20)
    await page.mouse.down()
    await page.mouse.move(cx+23,cy+20,{steps:4})
    await page.mouse.up()
    await page.getByText('框选估算',{exact:false}).first().waitFor()
    assert.ok(Math.abs((await values(result))[2]-840)<3)
    await click('纯深度')
    const boxReading=await values(cameraValues)
    await click('增强对比')
    assert.deepEqual(await values(cameraValues),boxReading)
    await page.mouse.move(centre.x+4,centre.y+4)
    await page.getByText('指针处无有效深度',{exact:true}).waitFor()
    await page.mouse.click(centre.x+4,centre.y+4)
    await page.waitForFunction(()=>!document.querySelector('.measure-lines'))
    assert.ok((await cameraValues.first().textContent()).includes('—'))
    await click('四宫格')
    // No clicks on camera frames are required for a scene-wide feature.
    const auto=page.getByRole('button',{name:'自动选点',exact:true})
    await auto.click()
    await overlay.waitFor()
    assert.equal(await marker.count(),4)
    assert.equal(await page.locator('.vision-tile.source').count(),1)
    assert.deepEqual(await values(result),[590,0,840])
    await click('深度图')
    await depthCanvas.waitFor()
    assert.deepEqual(await values(result),[590,0,840],'compare with depth without discarding the original point')
    await page.locator('.depth-picture .comparison-point').waitFor()
    await click('四宫格')
    assert.equal(await marker.count(),4)
    await click('清除选点')
    for (const name of ['头部左目','头部右目','左腕','右腕']) {
      await camera(name).click()
      await page.locator('.vision-tile.source').filter({has:camera(name)}).waitFor()
      const xyz=await values(result)
      assert.ok(xyz.length===3&&xyz.every((v,i)=>Math.abs(v-[590,0,840][i])<=3),JSON.stringify(xyz))
      const mm=await values(distances)
      assert.ok(mm.length===2&&mm.every(v=>Math.abs(v-361)<=4))
      assert.equal(await marker.count(),4,'one click identifies one point in all visible views')
      await overlay.waitFor()
      assert.equal(await overlay.locator('line').count(),2)
    }
    await click('清除选点')
    assert.equal(await marker.count(),0)
    assert.equal(await overlay.count(),0)
    await click('多图选点')
    await camera('右腕').click()
    assert.equal(await marker.count(),1)
    await click('深度图')
    await depthCanvas.waitFor()
    await click('四宫格')
    assert.equal(await marker.count(),1,'inspecting depth keeps the first manual mark')
    await click('自动补点')
    await overlay.waitFor()
    assert.equal(await marker.count(),4)
    await page.locator('.vision-tile.source').filter({has:camera('右腕')}).waitFor()
    await click('清除选点')
    for (const [i,name] of ['头部左目','头部右目','左腕','右腕'].entries()){
      await camera(name).click()
      assert.equal(await marker.count(),i+1)
      if(i>0)await overlay.waitFor()
    }
    assert.ok(Math.abs((await values(result))[2]-840)<4)
    await click('清除选点')
    await click('单击匹配')
    await click('操控台')
    await click('使能模拟控制')
    await click('视觉测量')
    assert.equal(await tiles.count(),0)
    assert.equal(await page.locator('.vision-tools .badge').innerText(),'已使能')
    assert.match(await page.locator('.vision-hint').innerText(),/切页不会停止运动/)
    await page.keyboard.press('Escape')
    await camera('头部左目').waitFor()
    await click('退出模拟')
    assert.deepEqual(await page.evaluate(()=>window.fixture.calls),[])
    // No click IPC method exists. The worker must use the captured JPEGs,
    // calibration and reference points even if the live robot has moved.
    await page.evaluate(()=>{window.fixture.delay=true;window.fixture.start()})
    await page.waitForFunction(()=>window.fixture.pending)
    await page.evaluate(()=>window.fixture.pause())
    await page.clock.fastForward(1000)
    assert.deepEqual(await page.evaluate(()=>window.fixture.released),[])
    await page.evaluate(()=>{window.fixture.delay=false;window.fixture.pending.finish()})
    await camera('左腕').waitFor()
    await page.getByText('拍摄时姿态',{exact:true}).waitFor()
    // Dense stereo runs on the same JPEGs, without a further capture.
    await click('深度图')
    await depthCanvas.waitFor({timeout:15000})
    const head=await depthCanvas.boundingBox()
    await page.mouse.click(head.x+head.width*.75,head.y+head.height*.5)
    await overlay.waitFor()
    const [z,range]=await values(cameraValues)
    assert.ok(Math.abs(z-1200)<35 && Math.abs(range-1342)<40,'off-axis Z and range must be distinct: '+[z,range])
    const [px,py,pz]=await values(result)
    assert.ok(Math.abs(px-1250)<35 && Math.abs(py+540)<35 && Math.abs(pz-450)<18)
    const [dl,dr]=await values(distances)
    assert.ok(await page.locator('.depth-controls time').isVisible(),'depth shows the original capture time')
    assert.ok(Math.abs(dl-Math.hypot(px-400,py-300,pz-1000))<2)
    assert.ok(Math.abs(dr-Math.hypot(px-300,py+100,pz-700))<2)
    await click('四宫格')
    await click('清除选点')
    // Only the two head cameras have texture in these decoded JPEGs.
    await auto.click()
    await overlay.waitFor()
    assert.equal(await marker.count(),2)
    for(const name of ['左腕','右腕'])assert.equal(await page.locator('.vision-tile').filter({has:camera(name)}).locator('.point-marker').count(),0)
    assert.ok(Math.abs((await values(result))[0]-1250)<12)
    await click('投影参考')
    assert.equal(await page.locator('.vision-tile .projected-point').count(),2)
    assert.equal(await marker.count(),2,'unverified projections must not become matching evidence')
    await click('投影参考')
    await click('放大左腕')
    await auto.click()
    await page.waitForFunction(()=>!!document.querySelector('.vision-hint.warn'))
    assert.equal(await marker.count(),0,'no made-up correspondence for a blank wrist image')
    assert.equal(await overlay.count(),0)
    await click('恢复四宫格')
    await click('清除选点')
    await click('放大头部左目')
    const box=await camera('头部左目').boundingBox()
    const width=Math.min(box.width,2*box.height)
    const x=box.x+box.width/2, y=box.y+box.height/2
    if(box.height>width/2+5)await page.mouse.click(x,box.y+1)
    else await page.mouse.click(box.x+1,y)
    assert.equal(await marker.count(),0,'ignore letterboxing')
    await page.mouse.click(x+width/4,y-width/8)
    await overlay.waitFor()
    assert.equal(await marker.count(),2)
    const xyz=await values(result)
    assert.ok(xyz.every((v,i)=>Math.abs(v-[1250,-540,750][i])<12),JSON.stringify(xyz))
    const oldDistances=await values(distances)
    assert.ok(Math.abs(oldDistances[0]-Math.hypot(850,840,250))<14)
    await click('恢复四宫格')
    await page.evaluate(()=>{
      const f=window.fixture
      f.status.data.feedback.arm_left.pos[0]+=.1
      f.status.data.feedback.chassis.vx=.02
      f.start()
    })
    await page.clock.fastForward(500)
    await page.evaluate(()=>window.fixture.pause())
    await page.clock.fastForward(3600000)
    assert.deepEqual(await values(distances),oldDistances)
    await overlay.waitFor()
    await camera('头部右目').click()
    await page.waitForFunction(()=>Math.abs(Number(document.querySelector('.point-coordinates strong').textContent)-1250)<8)
    await overlay.waitFor()
    assert.ok(Math.abs((await values(result))[1]+60)<8)
    await click('操控台')
    await click('视觉测量')
    await camera('头部左目').waitFor()
    assert.equal(await page.evaluate(()=>window.fixture.calls.filter(c=>c==='snapshot').length),1)
    await click('多图选点')
    const hit=async(name,u,v)=>{
      const b=await camera(name).boundingBox()
      const w=Math.min(b.width,b.height*2)
      await page.mouse.click(b.x+b.width/2+w*(u-400)/800,b.y+b.height/2+w*(v-200)/800)
    }
    await hit('头部左目',420,200)
    await page.locator('.vision-tile').filter({has:camera('头部右目')}).locator('.epipolar-guide').waitFor()
    const lens=page.locator('.vision-tile.source .vision-magnifier')
    await lens.waitFor()
    const mark=()=>marker.locator('g').evaluate(e=>e.transform.baseVal.getItem(0).matrix.e)
    const firstX=await mark()
    await page.keyboard.press('ArrowRight')
    assert.equal(await mark(),firstX+1,'arrow keys adjust a native pixel, not a CSS pixel')
    await page.keyboard.press('ArrowLeft')
    await page.keyboard.press('Tab')
    assert.equal(await lens.isVisible(),false,'blur must hide the previous magnified pixels')
    await hit('头部右目',380,310)
    await page.waitForFunction(()=>!!document.querySelector('.vision-hint.warn'))
    assert.equal(await marker.count(),2)
    assert.equal(await overlay.count(),0)
    // Editing the source after a bad second mark must not switch the anchor
    // to the incorrect mark or send the search back to the whole scene.
    await hit('头部左目',550,185)
    await page.waitForFunction(()=>!!document.querySelector('.vision-hint.warn'))
    await click('仅用首点')
    await overlay.waitFor()
    await page.locator('.vision-tile.source').filter({has:camera('头部左目')}).waitFor()
    const corrected=await values(result)
    assert.ok(corrected.every((v,i)=>Math.abs(v-[1250,-390,495][i])<14),JSON.stringify(corrected))
    await click('清除选点')
    await hit('头部左目',420,200)
    await hit('头部右目',387,203)
    await overlay.waitFor()
    assert.equal(await marker.count(),2)
    // The manual pair is plausible yet misaligned by several native pixels.
    // Refinement must use both hints, then recover the true 40 px disparity.
    const coarse=(await values(result))[0]
    await click('双目精修')
    await page.getByText(/双目精修完成/).waitFor()
    assert.ok(Math.abs((await values(result))[0]-1250)<20)
    assert.ok(Math.abs(coarse-1250)>80)
    assert.equal(await marker.count(),2)
    // A second hint on the correct scanline but 24 px off is geometrically
    // possible. It is outside the local search and must not be silently moved.
    await hit('头部右目',356,200)
    await page.locator('.point-results h2').filter({hasText:'手动估算'}).waitFor()
    const unverified=await values(result)
    await click('双目精修')
    await page.getByText(/保留手动估算/).waitFor()
    assert.deepEqual(await values(result),unverified)
    assert.equal(await marker.count(),2)
    assert.equal(await page.locator('.vision-tile.matched').count(),0)
    // Blank wrists can never provide texture support. A failed retry cannot
    // erase a manual result or copy the unrelated previous depth.
    await click('清除选点')
    await hit('左腕',460,200)
    await hit('右腕',420,200)
    await overlay.waitFor()
    const estimate=await values(result)
    await click('自动补点')
    await page.getByText(/保留手动估算/).waitFor()
    assert.deepEqual(await values(result),estimate)
    assert.equal(await marker.count(),2)
    await overlay.waitFor()
    await page.evaluate(()=>{window.fixture.status.data.feedback.chassis.vx=0;window.fixture.error='腕部画面未同步';window.fixture.start()})
    await click('重新采集')
    await page.getByText(/腕部画面未同步/).waitFor()
    assert.equal(await tiles.count(),4)
    assert.equal(await marker.count(),2,'failed refresh must preserve prior marks')
    await page.evaluate(()=>{window.fixture.error=null;window.fixture.pending=null;window.fixture.delay=true})
    await click('重新采集')
    await page.waitForFunction(()=>window.fixture.pending)
    await click('操控台')
    await page.waitForFunction(()=>window.fixture.released.includes(window.fixture.pending.id))
    await page.evaluate(()=>{window.fixture.delay=false;window.fixture.pending.finish()})
    await click('视觉测量')
    await camera('右腕').waitFor()
    assert.equal(await marker.count(),2)
    await click('重新采集')
    await page.waitForFunction(()=>document.querySelectorAll('.point-marker').length===0)
    await camera('左腕').waitFor()
    await page.evaluate(()=>window.fixture.end())
    assert.equal(await tiles.count(),0)
    // First capture failure still gives independent, non-measurable previews.
    await page.evaluate(()=>{window.fixture.error='四路取帧超时';window.fixture.start()})
    await page.getByRole('img',{name:'头部左目预览'}).click()
    assert.ok(await auto.isDisabled(),'ordinary preview is never used to pick features')
    assert.equal(await marker.count(),0)
    assert.equal(await overlay.count(),0)
    await page.evaluate(()=>{
      const f=window.fixture
      f.error=null;f.missingGrip=true;f.cup=true
      delete f.status.data.feedback.gripper_right
      delete f.status.data.ros.feedback_age_s.gripper_right
    })
    await page.waitForTimeout(210)
    assert.ok(await page.getByRole('button',{name:'重新采集'}).isEnabled(),'a missing jaw opening does not change arm or camera origins')
    await click('重新采集')
    await camera('左腕').waitFor()
    await page.getByText('缺少开度的指爪已隐藏').waitFor()
    await click('深度图')
    await depthCanvas.waitFor({timeout:15000})
    await click('纯深度')
    await depthCanvas.hover()
    const estimateToggle=page.getByRole('button',{name:'表面推算'})
    assert.equal(await estimateToggle.getAttribute('aria-pressed'),'true')
    await page.locator('.depth-probe').filter({hasText:'表面推算'}).waitFor()
    assert.match(await page.locator('.depth-probe').innerText(),/约 8\d\d mm|约 79\d mm/)
    await depthCanvas.click()
    await page.locator('.vision-hint').filter({hasText:'仅有表面推算'}).waitFor()
    assert.equal(await overlay.count(),0,'inferred pixels alone cannot produce gripper distances')
    await estimateToggle.click()
    assert.equal(await estimateToggle.getAttribute('aria-pressed'),'false')
    await depthCanvas.hover()
    await page.getByText('指针处无有效深度',{exact:true}).waitFor()
    const cup=await depthCanvas.boundingBox()
    await page.mouse.move(cup.x+.36*cup.width,cup.y+.22*cup.height)
    await page.mouse.down()
    await page.mouse.move(cup.x+.64*cup.width,cup.y+.78*cup.height,{steps:6})
    await page.mouse.up()
    assert.match(await page.locator('.vision-hint').innerText(),/框内同色表面估算/)
    assert.ok(Math.abs((await values(cameraValues))[0]-800)<25,'new frame uses its own parallax, not the previous plane')
    await depthCanvas.hover()
    await page.getByText('指针处无有效深度',{exact:true}).waitFor()
    await page.evaluate(()=>window.fixture.end())
    assert.ok(await page.evaluate(()=>window.fixture.calls.every(c=>typeof c==='string')),'measurement does not issue commands')
    assert.deepEqual(errors,[])
    console.log('PASS · four views, XYZ, distances, 3D overlay, local stereo, colour-guided box, manual rays, persistence and cancellation')
  } finally {
    await app.close()
    fs.rmSync(profile,{recursive:true,force:true})
  }
}
