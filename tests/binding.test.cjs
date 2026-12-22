// Real SSH handshake on loopback only. No device files, command channel or ROS.
const {test} = require('node:test')
const assert = require('node:assert/strict')
const {once} = require('node:events')
const {createHash} = require('node:crypto')
const {Server, utils} = require('ssh2')
const {RobotSession} = require('../desktop/transport.cjs')

const key = utils.generateKeyPairSync('ed25519')
const publicKey = utils.parseKey(key.public).getPublicSSH()
const pin = 'SHA256:' + createHash('sha256').update(publicKey).digest('base64').slice(0,-1)
const host = '192.0.2.11', username = 'operator', secret = 'fixture-password'

async function attempt(t, {trusted=null, accept=true, address=host, password=secret, remember=true, hostKey=key}={}) {
  const prompts=[], auth=[], logins=[], messages=[], errors=[]
  let confirmed = trusted===pin
  const server = new Server({hostKeys:[hostKey.private]}, peer => {
    peer.on('error', err=>errors.push(err))
    peer.on('authentication', ctx => {
      assert.ok(confirmed, 'no authentication request before independent confirmation or pin match')
      auth.push(ctx.method)
      if (ctx.method==='password' && ctx.username===username && ctx.password===secret) ctx.accept()
      else ctx.reject(['password'])
    })
  })
  server.listen(0,'127.0.0.1')
  await once(server,'listening')
  const done = Promise.withResolvers()
  const session = new RobotSession(msg=>messages.push(msg), done.resolve, trusted, {
    async confirm(target, fingerprint) {
      prompts.push([target,fingerprint])
      await new Promise(resolve=>setImmediate(resolve))
      confirmed = accept
      return accept
    },
    onLogin:record=>logins.push(record),
  })
  t.after(()=>{session.close(); if (server.address()) server.close()})
  const connect = session.client.connect.bind(session.client)
  session.client.connect = options => connect({...options, host:'127.0.0.1', port:server.address().port})
  session.client.exec = () => session.close()
  session.start({host:address,username,password,remember})
  const reason = await done.promise
  await new Promise(resolve=>server.close(resolve))
  // Either side can reject key exchange (SSH_DISCONNECT_KEY_EXCHANGE_FAILED).
  for (const error of errors) assert.ok(error.code===3 || error.level==='handshake',error.message)
  assert.equal(JSON.stringify({messages,reason,logins,prompts}).includes(password), false)
  assert.equal(session.enabled, false)
  return {prompts,auth,logins,reason}
}

test('SSH waits for confirmation and only saves after successful authentication',async t=>{
  const cancelled = await attempt(t,{accept:false})
  assert.deepEqual(cancelled.prompts,[[host,pin]])
  assert.deepEqual(cancelled.auth,[])
  assert.deepEqual(cancelled.logins,[])
  const failed = await attempt(t,{password:'incorrect-secret'})
  assert.ok(failed.auth.includes('password'))
  assert.deepEqual(failed.logins,[])
  const first = await attempt(t,{remember:false})
  assert.deepEqual(first.prompts,[[host,pin]])
  assert.deepEqual(first.logins,[{host,username,pin,remember:false}])
})

test('SSH still requires the bound key at another address, without re-prompting',async t=>{
  const address = '192.0.2.12'
  const match = await attempt(t,{trusted:pin,address})
  assert.deepEqual(match.prompts,[])
  assert.deepEqual(match.logins,[{host:address,username,pin,remember:true}])
  const failed = await attempt(t,{trusted:pin,address,password:'incorrect-secret'})
  assert.match(failed.reason,/认证失败/)
  assert.deepEqual(failed.logins,[])
  const changed = await attempt(t,{trusted:'SHA256:'+'A'.repeat(43),address})
  assert.match(changed.reason,/指纹/)
  assert.deepEqual(changed.prompts,[])
  assert.deepEqual(changed.auth,[])
  assert.deepEqual(changed.logins,[])
})

test('SSH requires Ed25519 even when the server offers another host key type',async t=>{
  const result = await attempt(t,{trusted:pin,hostKey:utils.generateKeyPairSync('ecdsa',{bits:256})})
  assert.match(result.reason,/Ed25519/)
  assert.deepEqual(result.auth,[])
  assert.deepEqual(result.prompts,[])
  assert.deepEqual(result.logins,[])
})
