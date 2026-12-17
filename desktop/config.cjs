const { lstatSync, readFileSync } = require('node:fs')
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

// Only the main process selects a file. Malformed overrides must not silently
// fall back to another robot. No trust-on-first-use and no persisted passwords.
function loadRobotConfig(userData, developmentRoot) {
  const files = [path.join(userData, 'robot.json')]
  if (developmentRoot) files.unshift(path.join(developmentRoot, 'configs', 'local', 'robot.json'))
  for (const file of files) {
    try {
      const stat = lstatSync(file)
      if (!stat.isFile() || stat.size > 4096) return null
      const config = JSON.parse(readFileSync(file, 'utf8').replace(/^\uFEFF/, ''))
      const {host, username, pin} = config
      if (Object.keys(config).length !== 3 || !validLogin(host, username) || !validPin(pin)) return null
      return Object.freeze({host, username, pin})
    } catch (error) {
      if (error.code !== 'ENOENT') return null
    }
  }
  return null
}
module.exports = {loadRobotConfig, validLogin, validPin}
