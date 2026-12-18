const {test} = require('node:test')
const assert = require('node:assert/strict')
const fs = require('node:fs')
const os = require('node:os')
const path = require('node:path')
const {validateTag, packageNames, manifest, missingAssets, checkArchive} = require('../scripts/desktop-assets.cjs')

test('only the requested release version can be packaged', () => {
  validateTag('v2.0.0', '2.0.0')
  for (const bad of ['v1.0.0', 'main', 'v2.0.0^', 'v2.0.0-beta', '2.0.0']) {
    assert.throws(() => validateTag(bad, '2.0.0'))
  }
})

test('eight versioned files are required, including both Mac architectures', t => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'package-test-'))
  t.after(() => fs.rmSync(dir, {recursive:true, force:true}))
  const files = packageNames('2.0.0')
  assert.equal(new Set(files).size, 8)
  for (const arch of ['arm64', 'x64']) {
    for (const ext of ['zip', 'dmg']) assert.ok(files.includes('R1-Console-2.0.0-mac-'+arch+'.'+ext))
  }
  for (const name of files) fs.writeFileSync(path.join(dir, name), 'abc')
  const hashes = manifest(dir, '2.0.0')
  assert.equal(hashes.size, 8)
  assert.equal(hashes.get(files[0]), 'ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad')
  assert.throws(() => manifest(dir, '2.0.1'))
  fs.writeFileSync(path.join(dir, 'robot.json'), '{}')
  assert.throws(() => manifest(dir, '2.0.0'))
  fs.unlinkSync(path.join(dir, 'robot.json'))
  fs.truncateSync(path.join(dir, files[0]))
  assert.throws(() => manifest(dir, '2.0.0'))
  fs.unlinkSync(path.join(dir, files[0]))
  assert.throws(() => manifest(dir, '2.0.0'))
})

test('retry skips identical assets and never overwrites a conflicting file', () => {
  const hashes = new Map([['one.zip', 'abc'], ['two.zip', 'def']])
  assert.deepEqual(missingAssets(hashes, [{name:'one.zip', digest:'sha256:abc'}]), ['two.zip'])
  for (const digest of [null, 'sha256:123']) {
    assert.throws(() => missingAssets(hashes, [{name:'one.zip', digest}]))
  }
})

test('reject unexpected, local and raw device files inside the application', () => {
  const base = ['package.json', 'desktop/main.cjs', 'desktop/preload.cjs', 'desktop/transport.cjs',
    'bridge/guard.py', 'dist/index.html', 'node_modules/ssh2/package.json']
  checkArchive(base)
  for (const file of ['configs/local/robot.json','node_modules/example/camera_calibration.json','dist/robot.json','desktop/key.pem','dist/mesh.stl','bridge/camera.jpg']) {
    assert.throws(() => checkArchive([...base, file]))
  }
  assert.throws(() => checkArchive(base.slice(1)))
})
