const {test}=require('node:test')
const assert=require('node:assert/strict')
const {branch,subject,inspect,push}=require('../scripts/check-repository.cjs')
test('require topic branches and conventional titles',()=>{
  for(const prefix of ['feat','fix','chore','docs'])branch(prefix+'/camera-timeout')
  for(const bad of ['main','HEAD','','feature/foo','feat/','fix/many/parts'])assert.throws(()=>branch(bad))
  subject('fix(bridge): 拒绝过期心跳')
  assert.throws(()=>subject('update'))
})
test('prevent direct main pushes, deleting main and rewriting tags',()=>{
  const empty='0'.repeat(40), sha='1'.repeat(40)
  push('HEAD '+sha+' refs/heads/fix/demo '+empty)
  assert.throws(()=>push('HEAD '+sha+' refs/heads/main '+empty))
  assert.throws(()=>push('(delete) '+empty+' refs/heads/main '+sha))
  assert.throws(()=>push('HEAD '+sha+' refs/tags/v1.0 '+sha))
})
test('block private settings, credentials and hardware data even when force-staged',()=>{
  inspect('configs/robot.example.json',Buffer.from('192.0.2.10'))
  for(const path of ['configs/local/robot.json','configs/camera_calibration.json','camera_calibration.json','recordings/image.png','dist/index.html','dump.mcap','signing.pfx',
    'r1-console-1700000000000.txt','data/r1-console-1700000000000.txt',
    'configs/site.local.json','test.local.yaml','.local/test.md','app.keystore','test.mobileprovision']) {
    assert.throws(()=>inspect(path,Buffer.alloc(0)))
  }
  for(const fragment of [['192','168','30','8'].join('.'),'SHA256:'+'a'.repeat(43),'ghp_'+'a'.repeat(36)]) {
    assert.throws(()=>inspect('README.md', Buffer.from(fragment)))
  }
})
