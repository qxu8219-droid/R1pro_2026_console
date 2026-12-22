const { createHash, randomUUID } = require('node:crypto')
const { lstatSync, readFileSync, writeFileSync, linkSync, renameSync, unlinkSync } = require('node:fs')
const { isIPv4 } = require('node:net')
const path = require('node:path')

function validPin(value) {
  return typeof value === 'string' && /^SHA256:[a-zA-Z0-9+/]{43}$/.test(value) &&
    Buffer.from(value.slice(7), 'base64').toString('base64') === value.slice(7) + '='
}
function validLogin(host, username) {
  return typeof host === 'string' && isIPv4(host) &&
    typeof username === 'string' && /^[a-z_][a-z_0-9-]{0,31}$/.test(username)
}

// Only a missing directory entry permits trying the next file. Broken links,
// unreadable files, unexpected fields and a failed read all block connection.
function read(file, valid) {
  const stat = lstatSync(file, {throwIfNoEntry:false})
  if (!stat) return null
  if (!stat.isFile() || stat.size > 4096) throw Error()
  const data = JSON.parse(readFileSync(file, 'utf8').replace(/^\uFEFF/, ''))
  if (!data || typeof data !== 'object' || Array.isArray(data) || !valid(data, Object.keys(data).length))
    throw Error()
  return data
}

function loginFile(development) {
  return development ? 'dev-login.local.json' : 'login.local.json'
}

function loadRobotConfig(userData, developmentRoot) {
  const loginFields = (data, size) => size === 3 && validLogin(data.host, data.username)
  let source
  try {
    for (const development of developmentRoot ? [true, false] : [false]) {
      source = development ? 'configs/local/robot.json' : '用户目录的 robot.json'
      const file = development ? path.join(developmentRoot, source) : path.join(userData, 'robot.json')
      const legacy = read(file, (data, size) => validPin(data.pin) && loginFields(data, size))
      if (!legacy) continue
      // Never rewrite robot.json or apply the last login to a different profile.
      const {host, username, pin} = legacy
      const profile = createHash('sha256').update(JSON.stringify([host, username, pin])).digest('hex')
      source = '用户目录的 ' + loginFile(development)
      const saved = read(path.join(userData, loginFile(development)), (data, size) =>
        typeof data.profile === 'string' && /^[0-9a-f]{64}$/.test(data.profile) && (size === 1 || loginFields(data, size)))
      return saved?.profile === profile ? {...saved, pin, development} : {...legacy, profile, development}
    }
    source = '用户目录的 binding.local.json'
    return read(path.join(userData, 'binding.local.json'), (data, size) =>
      validPin(data.pin) && (size === 1 || loginFields(data, size))) || {pin:null}
  } catch {
    return {error:source + ' 无效或无法读取。请按使用说明检查文件格式、权限和主机指纹，修复后重启应用。'}
  }
}

function saveRobotLogin(userData, config, {pin, host, username, remember}) {
  if (config.error || (config.pin !== null && pin !== config.pin) || !validPin(pin) ||
      !validLogin(host, username) || typeof remember !== 'boolean') throw Error('无效的设备绑定')
  if (pin === config.pin && config.host === (remember ? host : undefined) &&
      config.username === (remember ? username : undefined)) return
  const data = config.profile ? {profile:config.profile} : {pin}
  if (remember) Object.assign(data, {host, username})
  const target = path.join(userData, config.profile ? loginFile(config.development) : 'binding.local.json')
  const temp = path.join(userData, randomUUID() + '.local.json')
  // An initial bind must not replace a binding made by a concurrent client.
  try {
    writeFileSync(temp, JSON.stringify(data) + '\n', {flag:'wx', mode:0o600, flush:true})
    if (config.pin === null) linkSync(temp, target)
    else renameSync(temp, target)
  } finally {
    try { unlinkSync(temp) } catch {}
  }
}
module.exports = {loadRobotConfig, saveRobotLogin, validLogin, validPin}
