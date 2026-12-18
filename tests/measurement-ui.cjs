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
  const calls = [], picks = [], released = []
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
      const images=Object.fromEntries(cameras.map(c=>[c,canvas.toDataURL('image/jpeg')]))
      const sizes=Object.fromEntries(cameras.map(c=>[c,[800,400]]))
      const frame={id,images,sizes,
        joints:{left:[...f.arm_left.pos],right:[...f.arm_right.pos],torso:[...status.torso]},
        left:[.4,.3,1],right:[.3,-.1,.7]}
      if (window.fixture.delay) return new Promise(resolve=>{
        window.fixture.pending={id,finish:()=>resolve(frame)}
      })
      return frame
    },
    measure:(id,camera,u,v)=>new Promise(resolve=>picks.push({id,camera,u,v,resolve})),
    releaseSnapshot:id=>released.push(id),
  }
  window.fixture={calls,picks,released,status,pause(){clearInterval(timer)},start(){send();timer=setInterval(send,80)},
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
    for (const name of ['头部左目','头部右目','左腕','右腕']) {
      await camera(name).click()
      await marker.waitFor()
      const xyz=await values(result)
      assert.ok(xyz.length===3&&xyz.every((v,i)=>Math.abs(v-[590,0,840][i])<=3),JSON.stringify(xyz))
      const mm=await values(distances)
      assert.ok(mm.length===2&&mm.every(v=>Math.abs(v-361)<=4))
      assert.equal(await marker.count(),1)
      await overlay.waitFor()
      assert.equal(await overlay.locator('line').count(),2)
    }
    await click('清除选点')
    assert.equal(await marker.count(),0)
    assert.equal(await overlay.count(),0)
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
    await page.evaluate(()=>{window.fixture.delay=true;window.fixture.start()})
    await page.waitForFunction(()=>window.fixture.pending)
    await page.evaluate(()=>window.fixture.pause())
    await page.waitForTimeout(480)
    assert.deepEqual(await page.evaluate(()=>window.fixture.released),[],'do not throw away an in-flight capture on temporary feedback loss')
    await page.evaluate(()=>window.fixture.pending.finish())
    await page.waitForTimeout(100)
    assert.equal(await tiles.count(),0,'unverified snapshots cannot be clicked before fresh feedback')
    await page.evaluate(()=>{window.fixture.delay=false;window.fixture.pending=null;window.fixture.start()})
    await camera('左腕').waitFor()
    assert.equal(await page.evaluate(()=>window.fixture.calls.filter(k=>k==='snapshot').length),1)
    await click('放大左腕')
    const box=await camera('左腕').boundingBox()
    const width=Math.min(box.width,2*box.height)
    const x=box.x+box.width/2, y=box.y+box.height/2
    if(box.height>width/2+5)await page.mouse.click(x,box.y+1)
    else await page.mouse.click(box.x+1,y)
    assert.equal(await page.evaluate(()=>window.fixture.picks.length),0,'ignore letterboxing')
    await page.mouse.click(x+width/4,y-width/8)
    await page.waitForFunction(()=>window.fixture.picks.length===1)
    const pixel=await page.evaluate(()=>{
      const q=window.fixture.picks[0]
      q.resolve({target:[.7,-.1,1]})
      return [q.camera,q.u,q.v]
    })
    assert.ok(pixel[0]==='wrist_left'&&Math.abs(pixel[1]-600)<3&&Math.abs(pixel[2]-100)<3)
    await marker.waitFor()
    await page.waitForFunction(()=>document.querySelector('.point-coordinates strong')?.textContent==='700')
    assert.deepEqual(await values(result),[700,-100,1000])
    assert.deepEqual(await values(distances),[500,500])
    await click('恢复四宫格')
    await camera('头部右目').click()
    await page.evaluate(()=>window.fixture.picks[1].resolve({error:'无法可靠匹配'}))
    await page.getByText('无法可靠匹配',{exact:true}).waitFor()
    assert.equal(await overlay.count(),0)
    assert.equal(await marker.count(),0)
    await camera('右腕').click()
    await page.evaluate(()=>window.fixture.status.data.feedback.arm_left.pos[0]+=.1)
    await page.waitForFunction(()=>window.fixture.released.length===1)
    await page.evaluate(()=>window.fixture.picks[2].resolve({target:[.1,.2,.3]}))
    assert.equal(await marker.count(),0)
    await page.evaluate(()=>window.fixture.delay=true)
    await click('重新采集')
    await page.waitForFunction(()=>window.fixture.pending)
    await click('操控台')
    await page.waitForFunction(()=>window.fixture.released.includes(window.fixture.pending.id))
    await page.evaluate(()=>{window.fixture.delay=false;window.fixture.pending.finish()})
    await click('视觉测量')
    await camera('右腕').waitFor()
    await page.evaluate(()=>window.fixture.pause())
    await page.waitForFunction(()=>window.fixture.released.length===3)
    const preview=page.getByRole('img',{name:'头部左目预览'})
    await preview.waitFor()
    assert.equal(await tiles.count(),4)
    assert.ok(await page.getByRole('button',{name:'重新采集'}).isDisabled(),'stale feedback prevents a new snapshot')
    await page.evaluate(()=>{window.fixture.error='腕部画面未同步';window.fixture.start()})
    await click('重新采集')
    await page.getByText('腕部画面未同步',{exact:true}).waitFor()
    await preview.waitFor()
    const attempts=await page.evaluate(()=>window.fixture.picks.length)
    await preview.click()
    assert.equal(await marker.count(),0,'preview images are never measurable')
    assert.equal(await page.evaluate(()=>window.fixture.picks.length),attempts)
    // A reply can beat a feedback expiry by only a few ms. The image
    // must wait for a newer status before becoming eligible for picking.
    await page.evaluate(()=>{window.fixture.error=null;window.fixture.pending=null;window.fixture.delay=true})
    await click('重新采集')
    await page.waitForFunction(()=>window.fixture.pending)
    await page.evaluate(()=>{window.fixture.pause();window.fixture.pending.finish()})
    await page.waitForTimeout(100)
    assert.equal(await camera('头部右目').count(),0,'feedback predating the reply cannot validate the new image')
    await page.evaluate(()=>window.fixture.start())
    await camera('头部右目').waitFor()
    assert.equal(await preview.count(),0)
    await page.evaluate(()=>window.fixture.end())
    await page.waitForFunction(()=>window.fixture.released.length===5)
    assert.equal(await tiles.count(),0)
    assert.ok(await page.evaluate(()=>window.fixture.calls.every(c=>typeof c==='string')),'measurement does not issue commands')
    assert.deepEqual(errors,[])
    console.log('PASS · four views, XYZ, both distances, 3D overlay, zoom, cancellation and stale results')
  } finally {
    await app.close()
    fs.rmSync(profile,{recursive:true,force:true})
  }
}
