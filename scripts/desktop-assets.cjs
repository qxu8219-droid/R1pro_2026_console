// Only the final upload runs with a write token. It needs no npm dependencies.
const assert = require('node:assert/strict')
const {execFileSync} = require('node:child_process')
const {createHash} = require('node:crypto')
const fs = require('node:fs')
const path = require('node:path')
const {createRequire} = require('node:module')

const targets = {
  'linux-x64': ['linux-amd64.deb', 'linux-x86_64.AppImage'],
  'win-x64': ['win-x64.exe', 'win-x64.zip'],
  'mac-arm64': ['mac-arm64.dmg', 'mac-arm64.zip'],
  'mac-x64': ['mac-x64.dmg', 'mac-x64.zip'],
}

function validateTag(tag, version) {
  assert.match(tag, /^v\d+\.\d+\.\d+$/)
  assert.equal(tag, 'v' + version)
}

function packageNames(version, target) {
  assert.match(version, /^\d+\.\d+\.\d+$/)
  const suffixes = target ? targets[target] : Object.values(targets).flat()
  return suffixes.map(suffix => 'R1-Console-' + version + '-' + suffix)
}

function git(...args) {
  return execFileSync('git', args, {encoding:'utf8'}).trim()
}

function source(tag) {
  let sha = git('rev-parse', 'HEAD')
  if (tag) {
    assert.match(tag, /^v\d+\.\d+\.\d+$/)
    const ref = 'refs/tags/' + tag
    assert.equal(git('cat-file', '-t', ref), 'tag')
    sha = git('rev-parse', ref + '^{commit}')
    git('merge-base', '--is-ancestor', sha, 'origin/main')
    if (process.env.GITHUB_EVENT_NAME === 'push') {
      assert.equal(process.env.GITHUB_REF, ref)
      assert.equal(sha, process.env.GITHUB_SHA)
    } else {
      assert.equal(process.env.GITHUB_EVENT_NAME, 'workflow_dispatch')
      assert.equal(process.env.GITHUB_REF, 'refs/heads/main')
    }
  }
  const {version} = JSON.parse(git('show', sha + ':package.json'))
  const lock = JSON.parse(git('show', sha + ':package-lock.json'))
  assert.match(version, /^\d+\.\d+\.\d+$/)
  assert.equal(lock.version, version)
  assert.equal(lock.packages[''].version, version)
  if (tag) validateTag(tag, version)
  return {sha, version}
}

function checkArchive(entries) {
  for (const name of entries) {
    assert.match(name, /^(package\.json|bridge\/[^/]+\.py|desktop\/[^/]+\.cjs|dist\/index\.html|dist\/assets\/[^/]+\.(js|css)|node_modules\/.+)$/)
    assert.doesNotMatch(name, /(^|\/)(\.\.|robot\.json|camera_calibration\.json|\.env.*|id_rsa|id_ed25519)$|\.(pem|key|pfx|stl|urdf|mcap|bag|db3|log|node)$/i)
  }
  for (const required of ['package.json','desktop/main.cjs','desktop/preload.cjs','desktop/transport.cjs',
    'bridge/guard.py','dist/index.html','node_modules/ssh2/package.json']) {
    assert.ok(entries.includes(required), 'Missing from app.asar: ' + required)
  }
}

function stage(target, archive, destination) {
  const version = JSON.parse(fs.readFileSync('package.json')).version
  const asar = createRequire(path.resolve('package.json'))('@electron/asar')
  const names = asar.listPackage(archive).map(p => p.slice(1))
    .filter(p => !asar.statFile(archive, p).files)
  checkArchive(names.map(p => p.split(path.sep).join('/')))
  assert.equal(JSON.parse(asar.extractFile(archive, 'package.json')).version, version)
  for (const name of names) {
    if (name === 'package.json' || name.startsWith('node_modules' + path.sep)) continue
    assert.ok(asar.extractFile(archive, name).equals(fs.readFileSync(name)), 'Different packaged file: ' + name)
  }
  fs.mkdirSync(destination)
  for (const name of packageNames(version, target)) {
    const file = path.join('release', name)
    assert.ok(fs.lstatSync(file).isFile() && fs.statSync(file).size > 0)
    fs.copyFileSync(file, path.join(destination, name))
    console.log('Checked', name)
  }
}

function digest(file) {
  return createHash('sha256').update(fs.readFileSync(file)).digest('hex')
}

function manifest(dir, version) {
  const names = packageNames(version).sort()
  assert.deepEqual(fs.readdirSync(dir).sort(), names)
  return new Map(names.map(name => {
    const file = path.join(dir, name)
    const stat = fs.lstatSync(file)
    assert.ok(stat.isFile() && stat.size > 0, name)
    return [name, digest(file)]
  }))
}

function missingAssets(hashes, assets) {
  const missing = []
  for (const [name, hash] of hashes) {
    const existing = assets.find(asset => asset.name === name)
    if (existing) assert.equal(existing.digest, 'sha256:' + hash, 'Refusing to overwrite ' + name)
    else missing.push(name)
  }
  return missing
}

function publish(tag, dir) {
  const {version, sha} = source(tag)
  assert.equal(sha, process.env.BUILD_SHA)
  const hashes = manifest(dir, version)
  const sums = Array.from(hashes, ([name, hash]) => hash + '  ' + name + '\n').join('')
  console.log(sums)
  if (!tag) return // Dry run, no release API access.
  const file = path.join(dir, 'SHA256SUMS')
  fs.writeFileSync(file, sums, {flag:'wx'})
  hashes.set('SHA256SUMS', digest(file))
  const repo = process.env.GITHUB_REPOSITORY
  function releaseAssets() {
    const response = execFileSync('gh', ['api', 'repos/' + repo + '/releases/tags/' + tag])
    const release = JSON.parse(response)
    assert.equal(release.tag_name, tag)
    assert.equal(release.draft, false)
    return release.assets
  }
  const missing = missingAssets(hashes, releaseAssets())
  if (missing.length) {
    execFileSync('gh', ['release', 'upload', tag, '--repo', repo, ...missing.map(name => path.join(dir, name))],
      {stdio:'inherit'})
  }
  assert.deepEqual(missingAssets(hashes, releaseAssets()), [])
  console.log('Verified release assets for', tag, sha)
}

if (require.main === module) {
  const [command, ...args] = process.argv.slice(2)
  if (command === 'source') console.log(source(args[0]).sha)
  else if (command === 'stage') stage(...args)
  else if (command === 'publish') publish(...args)
  else throw Error('Expected source, stage or publish')
}
module.exports = {validateTag, packageNames, checkArchive, manifest, missingAssets}
