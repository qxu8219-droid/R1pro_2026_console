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
// Use the same directory as robot.json. Never substitute a different device's
// calibration. Only camera geometry may cross the SSH channel.
function loadCalibration(userData, developmentRoot) {
  try {
    let dir = userData
    if (developmentRoot) {
      const local = path.join(developmentRoot,'configs','local')
      if (lstatSync(path.join(local,'robot.json'), {throwIfNoEntry:false})) dir = local
    }
    const file = path.join(dir,'camera_calibration.json')
    const stat = lstatSync(file)
    if (!stat.isFile() || stat.size > 128*1024) return null
    const raw = JSON.parse(readFileSync(file,'utf8').replace(/^\uFEFF/,''))
    function vector(a,n) {
      if (!Array.isArray(a) || a.length!==n || !a.every(Number.isFinite)) throw Error()
      return a
    }
    function matrix(a,n) {
      if (!Array.isArray(a) || a.length!==n) throw Error()
      return a.map(row=>vector(row,n))
    }
    if (raw.status!==undefined && raw.status!=='ready_under_reported_gates') return null
    if (raw.head_stereo.baseline_gate_80_160mm!==undefined &&
        raw.head_stereo.baseline_gate_80_160mm!==true) return null
    const intrinsics = {}, head_extrinsics = {}, wrist_handeye = {}
    for (const side of ['left','right']) {
      const head='head_'+side, wrist='wrist_'+side
      for (const name of [head,wrist]) {
        const {model,K,D,image_size,status} = raw.intrinsics[name]
        const expected = name===head ? 'opencv_pinhole_rational_8d' : 'opencv_fisheye_equidistant_4d'
        if (status!==undefined && status!=='ready' || model!==expected ||
            !vector(image_size,2).every(n=>Number.isInteger(n) && n>=64 && n<=4096)) return null
        intrinsics[name] = {model,K:matrix(K,3),D:vector(D,name===head?8:4),image_size}
      }
      const fixed = raw.head_extrinsics[head], hand = raw.wrist_handeye[wrist]
      if ([fixed,hand].some(v=>v.status!==undefined && v.status!=='ready_under_reported_gates') ||
          hand.parent!==undefined && hand.parent!==side+'_gripper_link') return null
      head_extrinsics[head] = {T_torso4_camera:matrix(fixed.T_torso4_camera,4)}
      wrist_handeye[wrist] = {T_gripper_camera:matrix(hand.T_gripper_camera,4)}
    }
    const {T_head_left_head_right,baseline_m} = raw.head_stereo
    if (!Number.isFinite(baseline_m)) return null
    return {intrinsics,head_extrinsics,wrist_handeye,head_stereo:{T_head_left_head_right:matrix(T_head_left_head_right,4),baseline_m}}
  } catch { return null }
}
module.exports = {loadRobotConfig, loadCalibration, validLogin, validPin}
