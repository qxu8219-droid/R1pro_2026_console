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
    end(reason=''){clearInterval(timer);accept({type:'closed',reason})},
    arm(enabled){
      status.enabled=enabled
      status.data.state.mode=enabled?'armed':'disarmed'
      send()
    },
    notice(level,message,code){accept({type:'event',level,message,code})},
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
      // A label update can precede the WebGL compositor by a frame under Xvfb.
      await page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(()=>resolve()))))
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
    assert.ok(idle>100,'the initial model should be painted')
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
    let restored=await silhouette()
    for(let i=0;i<5&&Math.abs(idle-restored)>=idle*.02;i++)restored=await silhouette()
    assert.ok(Math.abs(idle-restored)<idle*.02,`disconnect must restore the offline model (${idle} vs ${restored})`)
    assert.deepEqual(await page.evaluate(()=>window.fixture.commands),[])
    // The fake preload intercepts every command. This window cannot access SSH.
    const arm=async()=>{
      await click('申请控制并使能')
      await page.locator('dialog input').check()
      await click('确认并使能')
      await page.evaluate(()=>window.fixture.arm(true))
      await page.getByText('已使能',{exact:true}).waitFor()
    }
    const calls=op=>page.evaluate(op=>window.fixture.commands.filter(c=>c.op===op).length,op)
    const reason=()=>page.getByRole('alert').innerText()
    await page.evaluate(()=>window.fixture.start())
    await waitRequest(4)
    await page.evaluate(()=>window.fixture.fail(3))
    await page.getByText('重试加载模型').waitFor()
    await arm()
    await click('末端')
    await click('上')
    await page.evaluate(()=>window.fixture.notice('warn','末端请求未执行：目标不可达','plan_rejected'))
    const beforePulse=await calls('pulse')
    await page.waitForTimeout(800)
    assert.ok(await calls('pulse')>beforePulse)
    assert.equal(await calls('stop'),0)
    assert.ok(await page.getByRole('button',{name:'上',exact:true}).isEnabled())
    assert.match(await reason(),/目标不可达/)
    await click('上')
    assert.equal(await page.getByRole('alert').count(),0,'the next request clears the old rejection')
    // A live tracking warning is neither a rejected plan nor a safety stop.
    await page.evaluate(()=>{
      const f=window.fixture
      f.status.data.ee_step={active:true,status:'running',axis:'z',mm:5,arm:'left',progress:.032,displacement_mm:.16,lateral_mm:1.22}
      f.send()
      f.notice('warn','末端侧偏提醒 · 左臂 Z+5 mm · 侧偏约 1.22 mm（超过提醒线 1.00 mm），沿向 0.16 mm，仅提醒')
    })
    const onWarning=await calls('pulse')
    await page.waitForTimeout(800)
    assert.match(await reason(),/末端侧偏提醒/)
    const feedback=page.locator('.motion-progress')
    assert.match(await feedback.innerText(),/侧偏 1\.22 mm/)
    await page.evaluate(()=>{
      Object.assign(window.fixture.status.data.ee_step,{progress:.6,displacement_mm:3,lateral_mm:2.6})
      window.fixture.send()
    })
    await feedback.getByText('侧偏 2.60 mm',{exact:true}).waitFor()
    assert.equal(await calls('stop'),0)
    assert.ok(await calls('pulse')>onWarning)
    assert.ok(await page.getByRole('button',{name:'上',exact:true}).isDisabled())
    assert.ok(await page.getByText('已使能',{exact:true}).isVisible())
    await page.evaluate(()=>{
      Object.assign(window.fixture.status.data.ee_step,{active:false,status:'done',progress:1,displacement_mm:5})
      window.fixture.send()
    })
    await feedback.getByText('轴向到位',{exact:true}).waitFor()
    assert.match(await feedback.innerText(),/侧偏 2\.60 mm/)
    assert.equal(await calls('stop'),0)
    assert.ok(await page.getByRole('button',{name:'上',exact:true}).isEnabled())
    await click('上')
    await page.evaluate(()=>{
      window.fixture.status.data.ee_step={active:false,status:'idle',progress:0}
      window.fixture.notice('warn','未能确认零速和制动','stop_unconfirmed')
      window.fixture.arm(false)
      window.fixture.notice('error','末端实际位移偏离目标路径')
      window.fixture.notice('error','指令过期，请重新操作')
    })
    await page.getByText('只读',{exact:true}).waitFor()
    assert.match(await reason(),/末端实际位移偏离目标路径/)
    assert.match(await reason(),/未能确认零速和制动/)
    assert.equal(await calls('stop'),0)
    assert.equal(await page.evaluate(()=>window.fixture.requests.length),4,'disarming must not retry a failed model')
    await arm()
    await page.evaluate(()=>{
      const f=window.fixture
      f.status.data.ee_step={active:true,status:'running',axis:'z',mm:3,arm:'left',progress:.3}
      f.send()
      f.pause()
    })
    await page.locator('.motion-progress').waitFor()
    await page.waitForTimeout(680)
    assert.equal(await page.locator('.motion-progress').count(),0)
    assert.equal(await page.locator('.system-end strong').textContent(),'—')
    await page.evaluate(()=>{window.fixture.status.data.ee_step={active:false,status:'idle',progress:0}})
    assert.equal(await calls('stop'),1)
    assert.match(await reason(),/反馈/)
    assert.ok(await page.getByRole('button',{name:'申请控制并使能'}).isDisabled())
    assert.equal(await page.getByText('未连接',{exact:true}).count(),0)
    const afterStop=await calls('pulse')
    await page.evaluate(()=>window.fixture.start()) // delayed enabled frames
    await page.waitForTimeout(210)
    assert.equal(await calls('pulse'),afterStop)
    assert.equal(await calls('stop'),1)
    await page.evaluate(()=>window.fixture.arm(false))
    await arm()
    await page.evaluate(()=>window.dispatchEvent(new Event('blur')))
    await page.evaluate(()=>window.fixture.arm(false))
    assert.match(await reason(),/失焦/)
    assert.equal(await calls('stop'),2)
    await arm()
    await page.evaluate(()=>{
      window.fixture.notice('warn','系统锁屏','native_stop')
      window.dispatchEvent(new Event('blur'))
      window.fixture.arm(false)
    })
    assert.equal(await calls('stop'),2,'the main process already stopped on lock')
    assert.match(await reason(),/系统锁屏/)
    await arm()
    await click('上')
    await page.evaluate(()=>window.fixture.notice('warn','普通提示'))
    await page.waitForTimeout(800)
    assert.equal(await calls('stop'),3,'warnings cannot dismiss the motion watchdog')
    assert.match(await reason(),/未收到运动确认/)
    await page.evaluate(()=>window.fixture.end('远端进程退出'))
    await page.getByText('未连接',{exact:true}).waitFor()
    assert.match(await reason(),/SSH.*断开/)
    assert.match(await reason(),/未收到运动确认/)
    await click('关闭通知')
    assert.equal(await page.getByRole('alert').count(),0)
    assert.deepEqual(errors,[])
    console.log('PASS · model, camera, plan refusal, telemetry gap, focus stop, timeout and SSH teardown')
  } finally {
    await app.close()
    fs.rmSync(profile,{recursive:true,force:true})
  }
}
