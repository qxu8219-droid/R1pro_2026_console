// Offline renderer regression. The test window has no preload, SSH client or
// hardware configuration. All feedback, vertices and delays originate here.
const path = require('node:path')
const assert = require('node:assert/strict')
const fs = require('node:fs')
const os = require('node:os')

if (process.versions.electron) {
  const {app, BrowserWindow} = require('electron')
  app.whenReady().then(() => {
    const win = new BrowserWindow({width:1360, height:900, webPreferences:{sandbox:true}})
    win.loadURL('about:blank')
  })
} else {
  main().catch(e => {console.error(e);process.exitCode = 1})
}

function mockRobot(status) {
  let accept, timer
  const requests = [], commands = []
  const names = ['left','right'].flatMap(side => [
    ...Array.from({length:7}, (_,i) => side+'_arm_joint'+(i+1)),
    side+'_gripper_finger_joint1',side+'_gripper_finger_joint2',
  ]).concat(['torso_joint1','torso_joint2','torso_joint3','torso_joint4'])
  const visual = '<visual><geometry><mesh filename="test.STL"/></geometry></visual>'
  const urdf = '<robot><link name="base_link">'+visual+'</link>'+names.map((name,i) =>
    '<link name="part'+i+'">'+(i===0?visual:'')+'</link>'+
    '<joint name="'+name+'" type="'+(name.includes('finger')?'prismatic':'revolute')+'">'+
    '<origin xyz="0 0 1"/><axis xyz="0 0 1"/><parent link="base_link"/><child link="part'+i+'"/></joint>'
  ).join('')+'</robot>'
  const vertices = new Uint8Array(134)
  const view = new DataView(vertices.buffer)
  view.setUint32(80,1,true)
  // One triangle in a vertical plane, reused by the stationary base and a joint.
  ;[0,0,0, 0,.5,0, 0,0,.45].forEach((v,i)=>view.setFloat32(96+i*4,v,true))
  status.data.dry_run = false
  status.data.ros.feedback_age_s.torso = .01
  const send = () => accept({...structuredClone(status),stamp:++status.stamp})
  window.robot = {
    defaults:async()=>null,
    listen:f=>{accept=f;return ()=>{}},
    command:c=>commands.push(c),
    camera:async()=>null,
    model:()=>new Promise(resolve=>requests.push(resolve)),
    disconnect:()=>window.fixture.end(),
  }
  window.fixture = {
    start(){send();timer=setInterval(send,90)},
    pause(){clearInterval(timer)},
    end(){clearInterval(timer);accept({type:'closed',reason:''})},
    load(i){requests[i]({urdf,meshes:{'test.STL':vertices}})},
    fail(i){requests[i]({urdf:'<robot/>',meshes:{}})},
    requests,commands,status,send,
  }
}

async function main(){
  const { _electron:electron } = require('playwright-core')
  const profile = fs.mkdtempSync(path.join(os.tmpdir(),'r1-viewport-'))
  const app = await electron.launch({executablePath:require('electron'),args:[
    __filename,'--user-data-dir='+profile,'--enable-unsafe-swiftshader',
  ]})
  try {
    const page = await app.firstWindow()
    page.setDefaultTimeout(6500)
    const errors = []
    page.on('pageerror',e=>errors.push(e.message))
    await page.addInitScript(mockRobot, require('../src/protocol.ts').simulated())
    await page.goto(require('node:url').pathToFileURL(path.resolve(__dirname,'../dist/index.html')).href)
    const badge = name => page.locator('.scene-tag').getByText(name,{exact:true}).waitFor()
    const click = name => page.getByRole('button',{name,exact:true}).click()
    const waitRequest = n => page.waitForFunction(n=>window.fixture.requests.length===n,n)
    async function silhouette() {
      // Crop status labels, controls and the fading toast out of the comparison.
      const {x,y,width,height}=await page.locator('.canvas canvas').boundingBox()
      const image=await page.screenshot({clip:{x:x+65,y:y+70,width:width-130,height:height-150}})
      // The compositor can dither the background between identical GPU draws.
      return app.evaluate(({nativeImage},data)=>{
        const pixels=nativeImage.createFromDataURL(data).toBitmap()
        let area=0
        for(let i=2;i<pixels.length;i+=4) if(pixels[i]<220)area++
        return area
      },'data:image/png;base64,'+image.toString('base64'))
    }
    await badge('外观示意')
    assert.equal(await page.evaluate(()=>window.fixture.requests.length),0)
    const idle = await silhouette()
    await page.evaluate(()=>window.fixture.start())
    await waitRequest(1)
    assert.ok(await page.locator('.enable-zone button').isDisabled())
    await click('相机画面')
    assert.ok(await page.locator('.enable-zone button').isDisabled())
    await click('三维视图')
    await page.evaluate(()=>window.fixture.end())
    await badge('外观示意')
    await page.evaluate(()=>window.fixture.start())
    await waitRequest(2)
    await page.evaluate(()=>window.fixture.load(0))
    await page.waitForTimeout(100)
    assert.ok(await page.locator('.enable-zone button').isDisabled())
    await page.evaluate(()=>window.fixture.fail(1))
    await click('重试加载模型')
    await waitRequest(3)
    await page.evaluate(()=>{
      window.fixture.status.data.ros.feedback_age_s.arm_right=.4
      window.fixture.send()
      window.fixture.load(2)
    })
    await badge('外观示意 · 等待关节反馈')
    await page.evaluate(()=>{window.fixture.status.data.ros.feedback_age_s.arm_right=.01})
    await badge('关节同步')
    assert.ok(await page.locator('.enable-zone button').isEnabled())
    const before = await silhouette()
    await page.evaluate(()=>{window.fixture.status.data.feedback.arm_left.pos[0]=1.5})
    await page.waitForTimeout(400)
    const moved = await silhouette()
    const delta = Math.abs(before-moved)
    assert.ok(delta>100,'the synthetic arm should move')
    await page.evaluate(()=>{
      window.fixture.status.data.ros.feedback_age_s.torso=.36
      window.fixture.status.data.feedback.arm_left.pos[0]=0
    })
    await badge('姿态已冻结')
    await page.waitForTimeout(200)
    assert.ok(Math.abs(moved-await silhouette())<delta*.1,'expired torso must freeze the entire pose')
    await page.evaluate(()=>{window.fixture.status.data.ros.feedback_age_s.torso=.01})
    await badge('关节同步')
    // No newer packets. The remaining 50 ms must elapse locally without
    // waiting for the separate application-wide disconnect watchdog.
    await page.evaluate(()=>{
      window.fixture.pause()
      window.fixture.status.data.ros.feedback_age_s.gripper_left=.30
      window.fixture.send()
    })
    await badge('姿态已冻结')
    await page.evaluate(()=>{
      window.fixture.status.data.ros.feedback_age_s.gripper_left=.01
      window.fixture.start()
    })
    await badge('关节同步')
    await click('相机画面')
    await click('三维视图')
    await badge('关节同步')
    assert.equal(await page.evaluate(()=>window.fixture.requests.length),3)
    await page.evaluate(()=>window.fixture.end())
    await badge('外观示意')
    assert.ok(Math.abs(idle-await silhouette())<idle*.02,'disconnect must restore the offline model')
    assert.deepEqual(await page.evaluate(()=>window.fixture.commands),[])
    assert.deepEqual(errors,[])
    console.log('PASS · auto-load, busy, reconnect, retry, live pose, freeze, resume, camera and teardown')
  } finally {
    await app.close()
    fs.rmSync(profile,{recursive:true,force:true})
  }
}
