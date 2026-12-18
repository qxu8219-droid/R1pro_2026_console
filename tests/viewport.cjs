// Offline renderer regression. The test window has no preload, SSH client or
// hardware configuration. All feedback, vertices and delays originate here.
const path = require('node:path')
const assert = require('node:assert/strict')
const fs = require('node:fs')
const os = require('node:os')

if (process.versions.electron) {
  const {app, BrowserWindow} = require('electron')
  app.whenReady().then(() => {
    // Keep the test window inside the default 1280px Xvfb screen.
    const win = new BrowserWindow({width:1240, height:900, webPreferences:{sandbox:true}})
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
  const send = () => {
    status.data.ee_step.reference_ready??={left:true,right:true}
    accept({...structuredClone(status),stamp:++status.stamp})
  }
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
      status.data.state.control_paused=false
      send()
    },
    controlPaused(paused){
      Object.assign(status.data.state,{control_paused:paused,brake_requested:true})
      if(paused){
        for(const key of ['step','ee_step','arm_jog'])status.data[key]={active:false,status:'idle',progress:0,reason:''}
        status.data.grip={active:false}
      }
      send()
    },
    repeatStatus(){accept(structuredClone(status))},
    notice(level,message,code,op,stamp){accept({type:'event',level,message,code,op,stamp})},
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
    const clockStart = new Date('2026-01-01T08:00:00Z')
    await page.clock.install({time:clockStart})
    await page.addInitScript(mockRobot, require('../src/protocol.ts').simulated())
    await page.goto(require('node:url').pathToFileURL(path.resolve(__dirname,'../dist/index.html')).href)
    const badge = (name,options) => page.locator('.scene-tag').getByText(name,{exact:true}).waitFor(options)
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
    async function stableFrame(expected) {
      // The renderer clock is simulated. Its animation frames cannot fence
      // the actual Xvfb compositor or a cold software GPU. Use host time
      // and require three consistent, non-empty paints at the same size.
      const samples=[]
      const deadline=performance.now()+15000
      await page.evaluate(()=>document.fonts.ready.then(()=>true))
      do {
        const size=await page.locator('.canvas canvas').evaluate(c=>
          [c.clientWidth,c.clientHeight,c.width,c.height].join('x'))
        const area=await silhouette()
        samples.push({size,area})
        const last=samples.slice(-3)
        if(last.length===3&&last.every(f=>f.size===size&&f.area>100&&Math.abs(f.area-area)<area*.005)&&
          (!expected||(size===expected.size&&Math.abs(area-expected.area)<expected.area*.02)))return {size,area}
        await new Promise(resolve=>setTimeout(resolve,80))
      }while(performance.now()<deadline)
      assert.fail('Model did not stabilize: '+JSON.stringify({expected,last:samples.slice(-6)}))
    }
    // Shader compilation can block the first React commit. Only give the
    // initial page load more time, not the simulated control deadlines.
    await badge('外观示意',{timeout:30000})
    assert.equal(await page.evaluate(()=>window.fixture.requests.length),0)
    const baseline=await stableFrame()
    const idle=baseline.area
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
    const {area:before} = await stableFrame()
    await page.evaluate(()=>{window.fixture.status.data.feedback.arm_left.pos[0]=1.5})
    await page.waitForTimeout(400)
    const {area:moved} = await stableFrame()
    const delta = Math.abs(before-moved)
    assert.ok(delta>100,'the synthetic arm should move')
    await page.evaluate(()=>{
      window.fixture.status.data.ros.feedback_age_s.torso=.36
      window.fixture.status.data.feedback.arm_left.pos[0]=0
    })
    await badge('姿态已冻结')
    await page.waitForTimeout(200)
    const {area:frozen} = await stableFrame()
    assert.ok(Math.abs(moved-frozen)<delta*.1,'expired torso must freeze the entire pose')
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
    const {area:restored}=await stableFrame(baseline)
    assert.ok(Math.abs(idle-restored)<idle*.02,`disconnect must restore the offline model (${idle} vs ${restored})`)
    assert.deepEqual(await page.evaluate(()=>window.fixture.commands),[])
    // Run all heartbeats and telemetry intervals while crossing each dismissal
    // boundary. fastForward would incorrectly simulate a stalled renderer.
    await page.clock.pauseAt(new Date(clockStart.getTime()+3600000))
    const elapse=ms=>page.clock.runFor(ms)
    const alert=page.getByRole('alert')
    async function expiresIn(ms=5000){
      await elapse(ms-1)
      assert.equal(await alert.count(),1,'notice must remain visible for five seconds')
      await elapse(1)
      await alert.waitFor({state:'hidden',timeout:1000})
    }
    // The fake preload intercepts every command. This window cannot access SSH.
    const arm=async()=>{
      await click('申请控制并使能')
      await page.locator('dialog input').check()
      await click('确认并使能')
      await page.evaluate(()=>window.fixture.arm(true))
      await page.getByText('已使能',{exact:true}).waitFor()
    }
    const calls=op=>page.evaluate(op=>window.fixture.commands.filter(c=>c.op===op).length,op)
    const reason=()=>alert.innerText()
    await page.evaluate(()=>window.fixture.start())
    await waitRequest(4)
    await page.evaluate(()=>window.fixture.fail(3))
    await page.getByText('重试加载模型').waitFor()
    await arm()
    const feedback=page.locator('.motion-progress')
    const button=name=>page.getByRole('button',{name,exact:true})
    async function checkRefusal(op,action){
      const count=await calls(op)
      await action.click()
      assert.equal(await calls(op),count+1)
      assert.ok(await action.isDisabled())
      await page.evaluate(op=>{
        const f=window.fixture
        const {stamp}=f.commands.findLast(c=>c.op===op)
        f.notice('warn','请求未执行','plan_rejected',op,stamp)
      },op)
      await elapse(800)
      assert.equal(await calls('stop'),0,'a confirmed unsent request must not time out')
      assert.ok(await action.isEnabled())
      assert.equal(await calls(op),count+1,'no automatic resubmission')
    }
    await click('距离步进')
    await click('中速')
    // The first reply to fresh idle telemetry must not wait another 80 ms.
    assert.ok(await page.evaluate(()=>{
      const f=window.fixture, n=f.commands.length
      f.send()
      f.repeatStatus()
      const sent=f.commands.slice(n)
      return sent.length===1&&sent[0].op==='pulse'&&sent[0].dir==='stop'&&sent[0].stamp===f.status.stamp
    }),'acknowledge a new idle frame immediately and exactly once')
    // A new action with an old local sample must never be sent or retried.
    // A fresh update before the telemetry watchdog can preserve the session.
    await page.evaluate(()=>{window.fixture.send();window.fixture.pause()})
    await elapse(310)
    await click('前进')
    assert.match(await reason(),/反馈延迟.*未发送/)
    await page.evaluate(()=>window.fixture.start())
    await elapse(800)
    assert.equal(await calls('step'),0)
    assert.equal(await calls('stop'),0)
    // A released manual command does not mean the chassis is stationary.
    // Every one-shot control has to wait, including the gripper.
    await page.evaluate(()=>{const f=window.fixture;f.status.data.feedback.chassis.vy=-.01;f.send()})
    await page.getByText('请等待底盘停稳再执行单步。',{exact:true}).waitFor()
    assert.ok(await button('前进').isDisabled())
    assert.ok(await button('停止').isEnabled())
    await click('机械臂')
    assert.ok(await button('左臂 J1 增加 1°').isDisabled())
    await click('末端')
    assert.ok(await button('上').isDisabled())
    await click('夹爪')
    assert.ok(await page.locator('.gripper .step button').last().isDisabled())
    await click('底盘')
    await click('按住移动')
    assert.ok(await button('前进').isEnabled())
    await click('距离步进')
    await page.evaluate(()=>{const f=window.fixture;f.status.data.feedback.chassis.vy=0;f.send()})
    for(const [op,key,action,fields,measurement,outcome] of [
      ['step','step',button('前进'),{dir:'forward',mm:50,traveled_mm:54.6},'54.6 / 50 mm','距离偏差'],
      ['jog','arm_jog',button('左臂 J1 增加 1°'),{arm:'left',joint:1,delta_deg:1,traveled_deg:.42},'0.42° / 1°','未到位'],
    ]){
      if(op==='jog')await click('机械臂')
      await action.click()
      const count=await calls(op)
      const pulses=await calls('pulse')
      if(op==='step')assert.equal(await page.evaluate(()=>window.fixture.commands.find(c=>c.op==='step').speed),.06)
      await page.evaluate(({key,fields})=>{
        const f=window.fixture
        f.status.data[key]={...fields,active:true,status:'holding',progress:.99}
        f.send()
        f.notice('warn','本步偏差，等待停稳')
      },{key,fields})
      await feedback.getByText('等待停稳',{exact:true}).waitFor()
      await elapse(800)
      assert.ok(await action.isDisabled())
      assert.ok(await button('夹爪').isDisabled())
      assert.ok(await button('停止并释放控制').isEnabled())
      assert.equal(await page.locator('.pad .pushed').count(),0,'holding should not indicate a drive command')
      await page.evaluate(key=>{
        const f=window.fixture
        Object.assign(f.status.data[key],{active:false,status:'incomplete'})
        if(key==='step')f.status.data.state.brake_requested=true
        f.send()
      },key)
      await feedback.getByText(outcome,{exact:true}).waitFor()
      assert.ok((await feedback.innerText()).includes(measurement))
      assert.doesNotMatch(await feedback.innerText(),/已完成|100%/)
      await expiresIn(4200)
      assert.match(await page.locator('.enable-zone').innerText(),/已请求制动.*下次底盘运动将松闸/)
      assert.ok(await action.isEnabled())
      // Reviewing the last notification should not navigate away from controls.
      await page.locator('footer .recent').click()
      assert.match(await reason(), /本步偏差/)
      await click('关闭通知')
      assert.equal(await calls('stop'),0)
      assert.ok(await action.isEnabled())
      assert.equal(await calls(op),count)
      assert.ok(await calls('pulse')>pulses)
      await checkRefusal(op,action)
    }
    await click('夹爪')
    await checkRefusal('grip',page.locator('.gripper .step button').last())
    await click('末端')
    const waitingReference=page.getByText('等待关节保持目标与反馈稳定。',{exact:true})
    const eeControls=page.locator('.controls')
    await click('高速')
    await click('底盘')
    assert.ok(await button('中速').evaluate(el=>el.classList.contains('selected')))
    await click('末端')
    assert.equal(await button('高速').getAttribute('aria-pressed'),'true')
    await page.evaluate(()=>{
      const f=window.fixture
      f.status.data.ee_step.reference_ready={left:false,right:true}
      f.send()
    })
    await waitingReference.waitFor()
    assert.equal(await eeControls.locator('.axis-buttons button:disabled').count(),6)
    assert.ok(await button('停止并释放控制').isEnabled())
    await eeControls.getByRole('button',{name:'右臂',exact:true}).click()
    assert.equal(await waitingReference.count(),0)
    assert.ok(await button('上').isEnabled())
    await eeControls.getByRole('button',{name:'左臂',exact:true}).click()
    await waitingReference.waitFor()
    await page.evaluate(()=>{
      const f=window.fixture
      f.status.data.ee_step.reference_ready.left=true
      f.send()
    })
    await waitingReference.waitFor({state:'hidden'})
    assert.equal(await calls('ee'),0,'a fresh reference must not start motion automatically')
    assert.equal(await calls('stop'),0)
    await click('上')
    assert.equal(await page.evaluate(()=>window.fixture.commands.findLast(c=>c.op==='ee').speed_mm_s),30)
    await page.evaluate(()=>{
      const f=window.fixture
      const {stamp}=f.commands.findLast(c=>c.op==='ee')
      f.notice('warn','末端请求未执行 · 目标不可达','plan_rejected','ee',stamp)
    })
    assert.match(await reason(),/目标不可达/)
    const beforePulse=await calls('pulse')
    await elapse(800)
    assert.ok(await calls('pulse')>beforePulse)
    assert.equal(await calls('stop'),0)
    assert.ok(await page.getByRole('button',{name:'上',exact:true}).isEnabled())
    await expiresIn(4200)
    async function planUp(){
      await click('上')
      await page.evaluate(()=>{
        const f=window.fixture
        f.status.data.ee_step={active:true,status:'planning',arm:'left',axis:'z',mm:5,
          progress:0,displacement_mm:0,lateral_mm:0,reason:'',reference_ready:{left:false,right:true}}
        f.send()
      })
      await feedback.getByText('规划中',{exact:true}).waitFor()
    }
    await planUp()
    const planningCount=await calls('ee')
    assert.ok(await button('低速').isDisabled())
    const planningPulse=await calls('pulse')
    assert.match(await feedback.innerText(),/左臂末端 Z.*5 mm/)
    assert.doesNotMatch(await feedback.innerText(),/侧偏|0%|到位/)
    assert.equal(await feedback.locator('progress').count(),0)
    assert.equal(await waitingReference.count(),0)
    assert.equal(await eeControls.locator('.axis-buttons button:disabled').count(),6)
    assert.ok(await button('底盘').isDisabled())
    assert.ok(await button('停止并释放控制').isEnabled())
    await elapse(160)
    const pulses=await page.evaluate(n=>window.fixture.commands.filter(c=>c.op==='pulse').slice(n),planningPulse)
    assert.ok(pulses.length>0&&pulses.every(c=>c.dir==='stop'&&c.speed===.06))
    await page.evaluate(()=>{
      const f=window.fixture
      const {stamp}=f.commands.findLast(c=>c.op==='ee')
      f.status.data.ee_step={active:false,status:'idle',progress:0,reason:''}
      f.send()
      f.notice('warn','末端请求未执行 · 求解超时','plan_rejected','ee',stamp)
    })
    assert.match(await reason(),/求解超时/)
    await expiresIn()
    assert.equal(await calls('stop'),0)
    assert.equal(await calls('ee'),planningCount)
    assert.ok(await button('上').isEnabled())
    await planUp()
    assert.equal(await page.getByRole('alert').count(),0,'the next request clears the old rejection')
    // A live tracking warning is neither a rejected plan nor a safety stop.
    await page.evaluate(()=>{
      const f=window.fixture
      f.status.data.ee_step={active:true,status:'running',axis:'z',mm:5,arm:'left',progress:.032,displacement_mm:.16,lateral_mm:1.22}
      f.status.data.ee_step.reference_ready={left:false,right:true}
      f.send()
      f.notice('warn','末端侧偏提醒 · 左臂 Z+5 mm · 侧偏约 1.22 mm（超过提醒线 1.00 mm），沿向 0.16 mm，仅提醒')
    })
    assert.match(await reason(),/末端侧偏提醒/)
    assert.equal(await waitingReference.count(),0,'an active move does not need a start reference')
    const onWarning=await calls('pulse')
    await elapse(800)
    assert.match(await feedback.innerText(),/侧偏 1\.22 mm/)
    await page.evaluate(()=>{
      Object.assign(window.fixture.status.data.ee_step,{progress:.6,displacement_mm:3,lateral_mm:2.6})
      window.fixture.send()
    })
    await feedback.getByText('侧偏 2.60 mm',{exact:true}).waitFor()
    await page.evaluate(()=>window.fixture.notice('info','普通状态更新'))
    await expiresIn(4200)
    assert.equal(await calls('stop'),0)
    assert.ok(await calls('pulse')>onWarning)
    assert.ok(await page.getByRole('button',{name:'上',exact:true}).isDisabled())
    assert.ok(await page.getByText('已使能',{exact:true}).isVisible())
    await page.evaluate(()=>{
      Object.assign(window.fixture.status.data.ee_step,{active:false,status:'done',progress:1,displacement_mm:5,reference_ready:{left:true,right:true}})
      window.fixture.send()
    })
    await feedback.getByText('轴向到位',{exact:true}).waitFor()
    assert.match(await feedback.innerText(),/侧偏 2\.60 mm/)
    assert.equal(await calls('stop'),0)
    assert.ok(await page.getByRole('button',{name:'上',exact:true}).isEnabled())
    // The guard still owns the arm while it waits for standstill. An
    // incomplete result may unlock a new step, but must never retry it.
    await click('上')
    const requested=await calls('ee')
    const pulseAtHold=await calls('pulse')
    await page.evaluate(()=>{
      const f=window.fixture
      Object.assign(f.status.data.ee_step,{active:true,status:'running',progress:.4,displacement_mm:2})
      f.send()
      f.notice('warn','末端进度偏差')
      Object.assign(f.status.data.ee_step,{status:'holding'})
      f.send()
      f.notice('warn','末端到位超时')
    })
    await feedback.getByText('等待停稳',{exact:true}).waitFor()
    assert.match(await reason(),/末端到位超时/)
    await elapse(800)
    assert.ok(await page.getByRole('button',{name:'上',exact:true}).isDisabled())
    await page.evaluate(()=>{
      const f=window.fixture
      Object.assign(f.status.data.ee_step,{active:false,status:'incomplete'})
      f.send()
      f.notice('info','末端停稳')
    })
    await feedback.getByText('未到位',{exact:true}).waitFor()
    await expiresIn(4200)
    assert.equal(await calls('ee'),requested)
    assert.ok(await calls('pulse')>pulseAtHold)
    assert.equal(await calls('stop'),0)
    assert.ok(await page.getByText('已使能',{exact:true}).isVisible())
    await click('上')
    assert.equal(await calls('ee'),requested+1)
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
    const stoppedPulses=await calls('pulse')
    await expiresIn()
    assert.equal(await calls('pulse'),stoppedPulses)
    assert.equal(await calls('arm'),1)
    assert.ok(await page.getByText('只读',{exact:true}).isVisible())
    assert.equal(await page.evaluate(()=>window.fixture.requests.length),4,'disarming must not retry a failed model')
    await arm()
    await page.evaluate(()=>{
      const f=window.fixture
      f.status.data.ee_step={active:true,status:'running',axis:'z',mm:3,arm:'left',progress:.3}
      f.send()
      f.pause()
    })
    await page.locator('.motion-progress').waitFor()
    const controlHeld=page.getByText('控制权保留，等待停稳和通信恢复。',{exact:true})
    const focus=()=>page.evaluate(()=>window.dispatchEvent(new Event('focus')))
    const blur=()=>page.evaluate(()=>window.dispatchEvent(new Event('blur')))
    const pauseState=value=>page.evaluate(value=>window.fixture.controlPaused(value),value)
    const expectNeutral=async()=>{
      const count=await calls('pulse')
      await pauseState(true)
      await controlHeld.waitFor()
      assert.equal(await calls('pulse'),count+1)
      assert.ok(await page.evaluate(()=>{
        const f=window.fixture
        const c=f.commands.findLast(c=>c.op==='pulse')
        return c.dir==='stop'&&c.stamp===f.status.stamp
      }),'only the new paused stamp authorizes a neutral heartbeat')
      await page.evaluate(()=>window.fixture.repeatStatus())
      assert.equal(await calls('pulse'),count+1,'a duplicate paused sample must not renew control')
      await pauseState(false)
      await page.getByText('已使能',{exact:true}).waitFor()
    }

    // Stale measurements must disappear while the lease may still be held.
    await elapse(349)
    assert.equal(await calls('pause'),0)
    await elapse(1)
    assert.equal(await calls('pause'),1)
    await elapse(330)
    assert.equal(await page.locator('.motion-progress').count(),0)
    assert.equal(await page.locator('.system-end strong').textContent(),'—')
    assert.equal(await calls('pause'),1)
    assert.equal(await calls('stop'),0)
    assert.match(await reason(),/反馈/)
    assert.ok(await button('上').isDisabled())
    assert.ok(await button('停止并释放控制').isEnabled())
    const afterGap=await calls('pulse')
    await page.evaluate(()=>window.fixture.start()) // delayed enabled frames
    await elapse(210)
    assert.equal(await calls('pulse'),afterGap)
    assert.ok(await button('上').isDisabled())
    await expectNeutral()
    assert.ok(await button('上').isEnabled())
    assert.equal(await calls('arm'),2)

    // Blur invalidates the pending acknowledgement. The 700 ms timer must
    // not release a paused owner, and no heartbeat may be sent in the background.
    await click('上')
    const requestedBeforeBlur=await calls('ee')
    await blur()
    assert.equal(await calls('pause'),2)
    assert.match(await reason(),/失焦/)
    const afterBlur=await calls('pulse')
    await pauseState(true)
    await elapse(850)
    assert.equal(await calls('stop'),0)
    assert.equal(await calls('pulse'),afterBlur)
    await focus()
    await expectNeutral()
    assert.equal(await calls('ee'),requestedBeforeBlur)
    await expiresIn(4150)

    // A delayed mouse-up must not convert a pre-pause press into a new step.
    const upBounds=await button('上').boundingBox()
    await page.mouse.move(upBounds.x+12,upBounds.y+12)
    await page.mouse.down()
    await expectNeutral()
    await page.mouse.up()
    assert.equal(await calls('ee'),requestedBeforeBlur,'no button activation can span a pause')

    // Leaving the control page with a key down discards its direction.
    await click('底盘')
    await click('按住移动')
    const forwards=()=>page.evaluate(()=>window.fixture.commands.filter(c=>c.op==='pulse'&&c.dir==='forward').length)
    await page.keyboard.down('w')
    const beforeLeaving=await forwards()
    assert.ok(beforeLeaving>0)
    assert.equal(await page.evaluate(()=>{
      const f=window.fixture,n=f.commands.length
      f.send()
      return f.commands.length-n
    }),0,'status arrivals must not repeat or override a held direction')
    await click('设备诊断')
    assert.equal(await calls('pause'),3)
    const onDiagnostics=await calls('pulse')
    await pauseState(true)
    await page.locator('header').getByText('控制已暂停',{exact:true}).waitFor()
    await page.locator('.diagnostics').getByText('已暂停，控制权保留',{exact:true}).waitFor()
    await click('操作记录')
    await elapse(500)
    assert.equal(await calls('pause'),3,'switching between inactive tabs keeps a single pause')
    assert.equal(await calls('pulse'),onDiagnostics)
    await click('操控台')
    await pauseState(false) // no foreground paused sample yet
    assert.ok(await button('前进').isDisabled())
    await expectNeutral()
    await page.keyboard.down('w') // repeat while held
    await elapse(200)
    assert.equal(await forwards(),beforeLeaving)
    await page.keyboard.up('w')
    await page.keyboard.press('w')
    assert.equal(await forwards(),beforeLeaving+1)
    assert.equal(await calls('arm'),2)

    // A telemetry gap ending right at the pause threshold cannot revive
    // a held direction even when the new status arrives before the next tick.
    await page.keyboard.down('w')
    await page.evaluate(()=>{window.fixture.send();window.fixture.pause()})
    await elapse(350)
    const beforeReturn=await forwards()
    await page.evaluate(()=>window.fixture.start())
    assert.equal(await calls('pause'),4)
    await elapse(160)
    assert.ok(await button('前进').isDisabled())
    await expectNeutral()
    await elapse(200)
    assert.equal(await forwards(),beforeReturn)
    await page.keyboard.up('w')

    // A pause initiated by the guard itself also clears the held direction.
    await page.keyboard.down('w')
    const unsolicited=await forwards()
    await expectNeutral()
    await elapse(200)
    assert.equal(await forwards(),unsolicited)
    await page.keyboard.up('w')

    const hidden=value=>page.evaluate(value=>{
      if(value)Object.defineProperty(document,'hidden',{configurable:true,value:true})
      else delete document.hidden
      document.dispatchEvent(new Event('visibilitychange'))
    },value)
    await hidden(true)
    assert.equal(await calls('pause'),5)
    const whenHidden=await calls('pulse')
    await pauseState(true)
    await elapse(200)
    assert.equal(await calls('pulse'),whenHidden)
    await hidden(false)
    await expectNeutral()

    // Native pause already sent. Explicit stop must supersede it and keep
    // queued enabled frames from resuming the previous session.
    await page.evaluate(()=>window.fixture.notice('warn','窗口最小化','native_pause'))
    await blur()
    assert.equal(await calls('pause'),5)
    assert.ok(await button('前进').isDisabled())
    await pauseState(true)
    assert.match(await reason(),/窗口最小化/)
    await expiresIn()
    assert.ok(await button('前进').isDisabled(),'the notice timer cannot release the paused controls')
    await click('停止并释放控制')
    assert.equal(await calls('stop'),1)
    await focus()
    const afterStop=await calls('pulse')
    await elapse(210)
    assert.equal(await calls('pulse'),afterStop)
    await page.evaluate(()=>window.fixture.arm(false))

    // An unconfirmed enable must still be cancelled, never paused.
    await click('申请控制并使能')
    await page.locator('dialog input').check()
    await click('确认并使能')
    await blur()
    assert.equal(await calls('stop'),2)
    await page.evaluate(()=>window.fixture.arm(false))
    await focus()
    await arm()
    await page.evaluate(()=>{
      window.fixture.notice('warn','系统锁屏','native_stop')
      window.dispatchEvent(new Event('blur'))
      window.fixture.arm(false)
    })
    assert.equal(await calls('stop'),2,'the main process already stopped on lock')
    assert.match(await reason(),/系统锁屏/)
    await focus()
    await expiresIn()
    await click('末端')
    // A repeated message is a new notice. Old timers must not hide it.
    const warn=message=>page.evaluate(text=>window.fixture.notice('warn',text),message)
    await warn('重复提示')
    assert.match(await reason(),/重复提示/)
    await elapse(3200)
    await warn('重复提示')
    await elapse(3000)
    assert.match(await reason(),/重复提示/)
    await warn('替换提示')
    assert.match(await reason(),/替换提示/)
    await expiresIn()
    await arm()
    await planUp()
    await page.keyboard.press('Escape')
    assert.equal(await calls('stop'),3,'Esc must still cancel during planning')
    await page.evaluate(()=>{
      const f=window.fixture
      f.status.data.ee_step={active:false,status:'idle',progress:0,reason:''}
      f.arm(false)
    })
    await page.getByText('只读',{exact:true}).waitFor()
    await arm()
    await click('上')
    await page.evaluate(()=>{
      const f=window.fixture
      const {stamp}=f.commands.findLast(c=>c.op==='ee')
      f.notice('warn','其他动作未执行','plan_rejected','step',stamp)
      f.notice('warn','之前的动作未执行','plan_rejected','ee',stamp-1)
      f.notice('warn','缺少操作信息','plan_rejected')
    })
    await page.evaluate(()=>window.fixture.notice('warn','普通提示'))
    await elapse(800)
    assert.equal(await calls('pause'),6,'warnings cannot dismiss the motion watchdog')
    assert.equal(await calls('stop'),3)
    assert.match(await reason(),/未收到运动确认/)
    assert.ok(await button('上').isDisabled())
    await elapse(500)
    assert.ok(await button('上').isDisabled(),'delayed enabled frames cannot lift the pause')
    await page.evaluate(()=>window.fixture.end('远端进程退出'))
    await page.getByText('未连接',{exact:true}).waitFor()
    assert.match(await reason(),/SSH.*断开/)
    assert.match(await reason(),/未收到运动确认/)
    await expiresIn()
    assert.ok(await page.getByText('未连接',{exact:true}).isVisible())
    await click('操作记录')
    assert.equal(await page.locator('.log-row').filter({hasText:'重复提示'}).count(),2)
    assert.equal(await page.locator('.log-row').filter({hasText:'末端侧偏提醒'}).count(),1)
    await warn('可提前关闭')
    await click('关闭通知')
    assert.equal(await page.getByRole('alert').count(),0)
    assert.deepEqual(errors,[])
    console.log('PASS · model, camera, notices, holding, pause handshake, stale input, manual stop and SSH teardown')
  } finally {
    await app.close()
    fs.rmSync(profile,{recursive:true,force:true})
  }
}
