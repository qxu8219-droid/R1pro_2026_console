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
  main(true).then(()=>main(false)).catch(e => {console.error(e);process.exitCode = 1})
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
    repeatStatus(){accept(structuredClone(status))},
    notice(level,message,code){accept({type:'event',level,message,code})},
    load(i){requests[i]({urdf,meshes:{'test.STL':vertices}})},
    fail(i){requests[i]({urdf:'<robot/>',meshes:{}})},
    requests,commands,status,send,
  }
}

async function main(software){
  const { _electron:electron } = require('playwright-core')
  const profile = fs.mkdtempSync(path.join(os.tmpdir(),'r1-viewport-'))
  const app = await electron.launch({executablePath:require('electron'),args:[
    __filename,'--user-data-dir='+profile,software?'--disable-webgl':'--enable-unsafe-swiftshader',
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
    if(software){
      assert.equal(await page.evaluate(()=>!!document.createElement('canvas').getContext('webgl2')),false)
      await badge('软件渲染')
      await page.getByText('无法显示 3D',{exact:false}).waitFor({state:'detached'})
    }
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
    // With no newer packets, the remaining 50 ms must elapse locally.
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
    if(software){
      await click('视觉测量')
      await click('模拟练习')
      await click('自动选点')
      const target=page.locator('.measure-lines circle').last()
      await target.waitFor()
      await page.waitForFunction(()=>Number(document.querySelector('.measure-lines circle:last-child')?.getAttribute('cy'))>0)
      const position=()=>target.getAttribute('cy')
      const first=await position()
      await click('缩小')
      await page.waitForFunction(y=>document.querySelector('.measure-lines circle:last-child')?.getAttribute('cy')!==y,first)
      assert.notEqual(await position(),first,'camera zoom must move the overlay')
      await click('重置视角')
      await page.waitForFunction(y=>Math.abs(Number(document.querySelector('.measure-lines circle:last-child')?.getAttribute('cy'))-Number(y))<1,first)
      assert.ok(Math.abs(Number(await position())-Number(first))<1)
      assert.deepEqual(errors,[])
      console.log('PASS · WebGL disabled, software model, pose updates and measurement overlay')
      return
    }
    // Simulate the GPU process disappearing while the viewport is mounted.
    // Already blocklisted GPUs exercise the startup fallback above.
    if(!await page.getByText('软件渲染',{exact:true}).count()){
      await page.locator('.canvas canvas').evaluate(canvas=>{
        const extension=canvas.getContext('webgl2').getExtension('WEBGL_lose_context')
        if(extension)extension.loseContext()
        else canvas.dispatchEvent(new Event('webglcontextlost',{cancelable:true}))
      })
      await badge('软件渲染')
      await stableFrame()
      assert.ok(await page.locator('.canvas canvas').evaluate(canvas=>!!canvas.getContext('2d')))
      assert.equal(await page.evaluate(()=>window.fixture.requests.length),3)
    }
    // Run every interval while crossing each dismissal boundary. fastForward
    // would incorrectly simulate a stalled renderer.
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
      await page.evaluate(()=>window.fixture.arm(true))
      await page.getByText('已使能',{exact:true}).waitFor()
    }
    const calls=op=>page.evaluate(op=>window.fixture.commands.filter(c=>c.op===op).length,op)
    const reason=()=>alert.innerText()
    await page.evaluate(()=>window.fixture.start())
    await waitRequest(4)
    await page.evaluate(()=>window.fixture.fail(3))
    await page.getByText('重试加载模型').waitFor()
    await click('申请控制并使能')
    assert.equal(await calls('arm'),1,'arming needs no confirmation dialog or feedback stamp')
    assert.deepEqual(await page.locator('dialog').count(),0)
    // Nothing is sent while no direction is held: there is no idle heartbeat.
    await elapse(1000)
    assert.equal(await calls('pulse'),0)
    await page.evaluate(()=>window.fixture.arm(true))
    await page.getByText('已使能',{exact:true}).waitFor()
    assert.deepEqual(await page.evaluate(()=>window.fixture.commands[0]),{op:'arm'})
    const feedback=page.locator('.motion-progress')
    const button=name=>page.getByRole('button',{name,exact:true})
    // A telemetry gap neither pauses nor blocks a command.
    await page.evaluate(()=>{window.fixture.send();window.fixture.pause()})
    await elapse(1500)
    await click('距离步进')
    await click('中速')
    await click('前进')
    assert.deepEqual(await page.evaluate(()=>window.fixture.commands.find(c=>c.op==='step')),
      {op:'step',dir:'forward',mm:50,speed:.06})
    await elapse(1000)
    assert.equal(await calls('stop'),0)
    assert.equal(await calls('pause'),0)
    assert.ok(await page.getByText('已使能',{exact:true}).isVisible())
    assert.equal(await alert.count(),0,'a silent robot raises no notice')
    // A moving chassis does not hold back any single action.
    await page.evaluate(()=>{const f=window.fixture;f.status.data.feedback.chassis.vy=-.01;f.send()})
    await click('机械臂')
    assert.ok(await button('左臂 J1 增加 1°').isEnabled())
    await click('末端')
    assert.ok(await button('上').isEnabled())
    await click('夹爪')
    assert.ok(await page.locator('.gripper .step button').last().isEnabled())
    await click('底盘')
    await click('距离步进')
    for(const [op,key,action,fields,measurement] of [
      ['step','step',button('前进'),{dir:'forward',mm:50,traveled_mm:40},'40.0 / 50 mm'],
      ['jog','arm_jog',button('左臂 J1 增加 1°'),{arm:'left',joint:1,delta_deg:1,traveled_deg:.42},'0.42° / 1°'],
    ]){
      if(op==='jog')await click('机械臂')
      const count=await calls(op)
      await action.click()
      assert.equal(await calls(op),count+1)
      await page.evaluate(({key,fields})=>{
        const f=window.fixture
        f.status.data[key]={...fields,active:true,status:'running',progress:.8}
        f.send()
      },{key,fields})
      await feedback.getByText('80%',{exact:true}).waitFor()
      assert.ok((await feedback.innerText()).includes(measurement))
      assert.ok(await action.isDisabled())
      await page.evaluate(key=>{
        const f=window.fixture
        Object.assign(f.status.data[key],{active:false,status:'done',progress:1})
        f.send()
      },key)
      await feedback.getByText('已完成',{exact:true}).waitFor()
      assert.ok(await action.isEnabled())
      assert.equal(await calls(op),count+1,'a finished action is never resubmitted')
      assert.equal(await calls('stop'),0)
    }
    // Robot-side messages are reported. None of them ends the session.
    await page.evaluate(()=>window.fixture.notice('warn','末端请求未执行 · 目标不可达'))
    assert.match(await reason(),/目标不可达/)
    await elapse(800)
    assert.equal(await calls('stop'),0)
    assert.ok(await page.getByText('已使能',{exact:true}).isVisible())
    await page.evaluate(()=>window.fixture.notice('error','底盘步进参数无效'))
    assert.match(await reason(),/底盘步进参数无效/)
    await elapse(800)
    assert.equal(await calls('stop'),0)
    assert.ok(await page.getByText('已使能',{exact:true}).isVisible())
    await expiresIn(4200)
    // End-effector buttons wait only for the solver, never for feedback.
    await click('末端')
    await page.evaluate(()=>{const f=window.fixture;f.status.data.ee_step.reason='机械臂模型缺失或关节链无效';f.send()})
    await page.getByText('机械臂模型缺失或关节链无效',{exact:true}).waitFor()
    assert.ok(await button('上').isDisabled())
    await page.evaluate(()=>{const f=window.fixture;f.status.data.ee_step.reason='';f.send()})
    assert.ok(await button('上').isEnabled())
    await click('上')
    assert.deepEqual(await page.evaluate(()=>window.fixture.commands.findLast(c=>c.op==='ee')),
      {op:'ee',axis:'z',arm:'left',mm:5,speed_mm_s:7.5})
    // Focus loss, page visibility and tab switches send nothing and keep control.
    const blur=()=>page.evaluate(()=>window.dispatchEvent(new Event('blur')))
    const hidden=value=>page.evaluate(value=>{
      if(value)Object.defineProperty(document,'hidden',{configurable:true,value:true})
      else delete document.hidden
      document.dispatchEvent(new Event('visibilitychange'))
    },value)
    await click('底盘')
    await click('按住移动')
    const forwards=()=>page.evaluate(()=>window.fixture.commands.filter(c=>c.op==='pulse'&&c.dir==='forward').length)
    await page.keyboard.down('w')
    await elapse(400)
    const held=await forwards()
    assert.ok(held>=4,'a held direction is repeated')
    assert.equal(await page.evaluate(()=>{
      const f=window.fixture,n=f.commands.length
      f.send()
      return f.commands.length-n
    }),0,'status arrivals must not repeat or override a held direction')
    await blur()
    await hidden(true)
    await click('设备诊断')
    await click('操作记录')
    await click('操控台')
    await elapse(1000)
    assert.equal(await calls('pause'),0)
    assert.equal(await calls('stop'),0)
    assert.ok(await forwards()>held,'the held direction keeps being sent')
    await page.keyboard.up('w')
    await elapse(200)
    assert.equal(await page.evaluate(()=>window.fixture.commands.findLast(c=>c.op==='pulse').dir),'stop')
    await hidden(false)
    await page.getByText('已使能',{exact:true}).waitFor()
    assert.ok(await button('前进').isEnabled())
    // A stop issued by the main process is shown without being sent twice.
    await page.evaluate(()=>window.fixture.notice('warn','按下 Esc','native_stop'))
    assert.equal(await calls('stop'),0,'the desktop already forwarded this stop')
    await page.evaluate(()=>window.fixture.arm(false))
    await page.getByText('只读',{exact:true}).waitFor()
    assert.match(await reason(),/按下 Esc/)
    await expiresIn()
    await arm()
    await page.keyboard.press('Escape')
    assert.equal(await calls('stop'),1)
    await page.evaluate(()=>window.fixture.arm(false))
    await page.getByText('只读',{exact:true}).waitFor()
    // A refused enable request unlocks the button at once; no reply is awaited.
    await click('申请控制并使能')
    assert.ok(await page.locator('.enable-zone button').isDisabled())
    await page.evaluate(()=>window.fixture.notice('warn','其他控制台已占用机器人'))
    // The button is already visible. Wait for React to commit the refusal.
    await page.locator('.enable-zone button:enabled').waitFor()
    assert.ok(await page.locator('.enable-zone button').isEnabled())
    assert.match(await reason(),/其他控制台已占用机器人/)
    await arm()
    // A repeated message is a new notice. Old timers must not hide it.
    await click('末端')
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
    // Lose the keyup when a session ends. Reconnecting must never replay it.
    await click('底盘')
    await page.evaluate(()=>window.dispatchEvent(new KeyboardEvent('keydown',{key:'w'})))
    assert.equal(await page.evaluate(()=>window.fixture.commands.at(-1).dir),'forward')
    const beforeDisconnect=await calls('pulse')
    await page.evaluate(()=>window.fixture.end('远端进程退出'))
    await page.getByText('未连接',{exact:true}).waitFor()
    assert.match(await reason(),/SSH.*断开/)
    await expiresIn()
    assert.equal(await calls('stop'),1,'ending the session sends nothing to the robot')
    assert.ok(await page.getByText('未连接',{exact:true}).isVisible())
    await click('操作记录')
    assert.equal(await page.locator('.log-row').filter({hasText:'重复提示'}).count(),2)
    assert.equal(await page.locator('.log-row').filter({hasText:'目标不可达'}).count(),1)
    await warn('可提前关闭')
    await click('关闭通知')
    assert.equal(await page.getByRole('alert').count(),0)
    await click('操控台')
    await page.evaluate(()=>window.fixture.arm(false))
    await waitRequest(5)
    await page.evaluate(()=>window.fixture.fail(4))
    await page.getByText('重试加载模型').waitFor()
    await arm()
    await elapse(400)
    assert.equal(await calls('pulse'),beforeDisconnect,'held direction must not survive a session boundary')
    await page.keyboard.press('w')
    assert.deepEqual(await page.evaluate(()=>window.fixture.commands.slice(-2).map(c=>c.dir)),['forward','stop'])
    // A new ROS session can start with none or only some of the subscriptions populated.
    await page.evaluate(()=>{const f=window.fixture;f.status.data.feedback={};f.send()})
    await click('设备诊断')
    const diagnostics=page.locator('.diagnostics')
    await diagnostics.getByText('末端位置 · m').waitFor()
    assert.equal(await diagnostics.locator('.detail').filter({hasText:'底盘故障'}).locator('b').innerText(),'—')
    await page.evaluate(()=>{
      const f=window.fixture
      f.status.data.feedback={faults:{active:[]},ee_left:{pos:[.1,.2,.3],frame:'base_link'}}
      f.send()
    })
    await diagnostics.getByText('0.100 / 0.200 / 0.300',{exact:true}).waitFor()
    assert.equal(await diagnostics.locator('.detail').filter({hasText:'右臂'}).locator('b').innerText(),'—')
    await page.keyboard.press('Escape')
    assert.equal(await calls('stop'),2)
    assert.deepEqual(errors,[])
    console.log('PASS · model, camera, notices, unstamped commands, telemetry gap, focus, manual stop and SSH teardown')
  } finally {
    await app.close()
    fs.rmSync(profile,{recursive:true,force:true})
  }
}
