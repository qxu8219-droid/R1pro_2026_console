// Run with Node alone so the public-source checks work before npm ci.
const { execFileSync } = require('node:child_process')
const { readFileSync } = require('node:fs')
const assert = require('node:assert/strict')

function git(...args) {
  return execFileSync('git', args, {encoding:'utf8', maxBuffer:16*1024*1024}).trimEnd()
}
function branch(name) {
  assert.match(name, /^(feat|fix|docs|chore)\/[a-z0-9]+(-[a-z0-9]+)*$/, '请使用 feat/、fix/、docs/ 或 chore/ 短分支和小写连字符主题')
}
function subject(title) {
  assert.match(title, /^(feat|fix|docs|chore|test|ci|build|refactor|perf|style|revert)(\([a-zA-Z0-9_.-]+\))?!?: \S.+$/, '提交和 PR 标题须使用 Conventional Commits')
}
function inspect(path, bytes) {
  const forbidden = /(^|\/)(node_modules|dist|release|\.env[^/]*|\.ssh|\.venv|logs|recordings|snapshots|\.local|configs\/local|robot\.json|camera_calibration\.json|id_rsa|id_ed25519|pose-replay\.png)(\/|$)|\.(?:local\.(?:json|ya?ml)|keystore|mobileprovision|pem|key|p12|ppk|pfx|bag|db3|mcap|urdf|stl|log|zip|exe|deb|appimage|dmg|mp4|avi|mov|webm|jpe?g|webp|gif)$/i
  assert(!/(^|\/)r1-console-\d+\.txt$/i.test(path), '禁止提交导出的控制台记录 · '+path)
  assert(!forbidden.test(path), '禁止提交本地配置、资产或产物 · '+path)
  assert(bytes.length <= 2*1024*1024, '超过 2 MiB，请单独交付 · '+path)
  if (['build/icon.png','docs/simulator.png'].includes(path)) return
  const value = bytes.toString('utf8')
  assert(!bytes.includes(0) && !/\.png$/i.test(path), '未审查的二进制文件 · '+path)
  const privateData = /-----BEGIN [\w ]*PRIVATE KEY-----|\bgh[pousr]_[a-zA-Z0-9]{30,}|\bgithub_pat_[a-zA-Z0-9_]{40,}|\b(?:10\.\d{1,3}|172\.(?:1[6-9]|2\d|3[01])|192\.168)\.\d{1,3}\.\d{1,3}\b|SHA256:[a-zA-Z0-9+/]{43}(?![a-zA-Z0-9+/])/
  assert(!privateData.test(value), '可能包含私有地址、主机指纹或凭据 · '+path)
}
function checkIndex(){
  for(const line of git('ls-files','--stage','-z').split('\0').filter(Boolean)){
    const [, mode, oid, file] = line.match(/^(\d+) ([0-9a-f]+) 0\t(.+)$/s) || []
    assert(file && /^100(644|755)$/.test(mode), '不接受冲突项、符号链接或子模块')
    assert(Number(git('cat-file','-s',oid)) <= 2*1024*1024, '超过 2 MiB · '+file)
    inspect(file,execFileSync('git',['cat-file','blob',oid],{maxBuffer:3*1024*1024}))
  }
}
function checkVersion(ref, tag){
  const load = file=>JSON.parse(git('show',ref+':'+file))
  const {version}=load('package.json')
  const lock=load('package-lock.json')
  assert.match(version,/^(0|[1-9]\d*)\.(0|[1-9]\d*)\.(0|[1-9]\d*)$/)
  assert.equal(lock.version,version)
  assert.equal(lock.packages[''].version,version)
  if(tag){
    assert.equal(tag,version==='1.0.0'?'v1.0':'v'+version,'标签与应用版本不一致')
    assert(git('show',ref+':CHANGELOG.md').includes('## ['+tag+']'),'缺少 CHANGELOG 条目')
    assert(git('show',ref+':docs/releases/'+tag+'.md').includes(tag),'缺少发布说明')
  }
}
function checkTag(tag,ref){
  assert.equal(git('cat-file','-t',ref),'tag','仅可发布带注释的标签')
  const sha=git('rev-parse',ref+'^{commit}')
  assert.equal(sha,git('rev-parse','origin/main'),'标签必须指向已同步的 origin/main')
  checkVersion(sha,tag)
}
function push(input){
  for(const line of input.trim().split('\n').filter(Boolean)){
    const [,local,remote,old]=line.split(' ')
    if(remote.startsWith('refs/tags/')){
      assert(/^0+$/.test(old) && !/^0+$/.test(local),'禁止移动或删除已发布标签')
      checkTag(remote.slice(10),local)
    }else if(remote.startsWith('refs/heads/')){
      branch(remote.slice(11))
      if(!/^0+$/.test(old) && !/^0+$/.test(local))git('merge-base','--is-ancestor',old,local)
    }
  }
}
if(require.main===module){
  try{
    const [action='index',arg]=process.argv.slice(2)
    switch(action){
      case 'commit': branch(git('branch','--show-current'));checkIndex();break
      case 'message': subject(readFileSync(arg,'utf8').split(/\r?\n/)[0]);break
      case 'push': push(readFileSync(0,'utf8'));break
      case 'index': checkIndex();break
      case 'ci': {
        if(process.env.GITHUB_EVENT_NAME==='pull_request'){
          const {pull_request:pr}=JSON.parse(readFileSync(process.env.GITHUB_EVENT_PATH,'utf8'))
          branch(pr.head.ref);subject(pr.title)
          git('diff','--check',pr.base.sha+'...'+pr.head.sha)
        }else git('diff-tree','--root','--check','-r','HEAD')
        checkIndex();checkVersion('HEAD');break
      }
      case 'tag': checkTag(arg,'refs/tags/'+arg);break
      default: throw Error('未知检查模式')
    }
    console.log('Git checks passed · '+action)
  }catch(e){
    console.error(e.message)
    process.exitCode=1
  }
}
module.exports={branch,subject,inspect,push}
