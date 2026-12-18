# Git 开发、合并与发布规范

日常开发采用 **最新 main → 短分支 → 小步提交 → PR → CI 与独立审阅 → Squash 合并 → 快进同步**。适用于源码、配置、文档、CI 及自动化代理。首次空仓导入已有控制台并建立 v1.0 基线是一次性初始化，后续变更都走 PR。

## 1. 开始任务

先读 [AGENTS.md](AGENTS.md)、[使用与验证说明](README.md)、[变更记录](CHANGELOG.md) 以及相关版本的验收边界。保留工作区已有改动。确认远端、任务范围、依赖、验证方法及回退路径。

```bash
git status -sb
git remote -v
git log -5 --oneline
git fetch origin
git switch -c feat/camera-latency origin/main
```

首次克隆后执行 `git config --get core.hooksPath` 并检查已有钩子。没有自定义钩子时执行 `npm run hooks:install`，只修改当前仓库配置。有自定义钩子时将本仓库的检查接入已有流程。Git 克隆不会自动启用钩子。

| 分支 | 用途 | 示例 |
| --- | --- | --- |
| `feat/` | 新能力 | `feat/pose-history` |
| `fix/` | 故障和回归修复 | `fix/focus-stop` |
| `docs/` | 文档和操作说明 | `docs/camera-guide` |
| `chore/` | 依赖、CI、发布准备 | `chore/release-1-0-1` |

分支主题用小写字母、数字和连字符。一项任务一个分支。沿用同一未合并 PR 处理澄清和评审反馈。独立任务从最新主线开始。若 `fetch` 失败，记录真实基线，恢复后再检查远端差异和合并条件。

## 2. 实现与提交

- 按行为拆分可单独验证的提交。修复先复现，行为变化与回归测试一起提交。把无关重构、资产更新和发布准备拆开。
- 使用 `类型(可选范围): 动作与对象`。可用类型为 `feat`、`fix`、`docs`、`chore`、`test`、`ci`、`build`、`refactor`、`perf`、`style`、`revert`。破坏兼容性的变更加 `!`，正文写出迁移方式。PR 标题沿用相同格式。同步主线产生的真实 merge commit 可用 Git 默认标题。
- 显式选择路径，检查文件和全部暂存差异。不要用 `git add .`、`git add -A`、`--no-verify` 或强制添加被忽略内容来省略检查。
- 不提交设备配置、密钥、内网地址、原始诊断和操作日志、相机画面、回放数据、模型网格、安装包、依赖缓存和虚拟环境。示例只用文档专用地址与占位符。二进制白名单仅含图标和经脱敏审查的模拟界面图，单文件上限 2 MiB。检查脚本只能识别部分模式，仍需人工复核每次提交及 PR 历史。

```bash
git diff --check
git add -- bridge/guard.py tests/test_guard.py
git diff --cached --check
git diff --cached --stat
git diff --cached
npm run check:repo
git commit -m "fix(guard): 拒绝已过期的运动请求"
git push -u origin HEAD
```

## 3. 验证

| 范围 | 最小证据 |
| --- | --- |
| 所有变更 | 暂存内容检查、仓库检查和 PR CI。记录命令、平台、提交及结果 |
| 前端、桌面端、SSH、配置与控制 | `npm ci`、`npm run build`、`npm test`、`npm run test:ui`。Linux 无桌面时可用 Xvfb |
| ROS、控制与安全逻辑 | 补充相应异常路径测试，在有 Humble 的本机执行 `python3 -B tests/ros_loopback.py`。报告心跳、时效、失焦、互斥或限幅等受影响项 |
| 打包与跨平台兼容 | 在受影响系统检查启动、配置隔离、只读默认状态、模拟和退出。记录架构、签名、校验值及未测项 |
| 真机影响 | 独立记录型号、SDK、预期动作、现场监护、停车条件和结论。只读、模拟、离线 ROS 与真机运动分别记录 |

CI 只运行离线测试，不访问机器人。实机验证需在明确授权和现场安全条件下进行，参阅[操作卡](docs/操作卡.md)。没有硬件或目标系统时，在 PR 中标明未测项和影响。必要检查失败先修复再提交验收，不能用历史结果替代当前版本证据。

## 4. PR、审阅与同步

1. 向 `main` 提交小 PR，填写[模板](.github/pull_request_template.md)。标注范围、依赖、可复核的结果、风险、未确认假设及回退方法。相关文档和 `CHANGELOG.md` 的未发布部分同步更新。
2. 最新 head 通过 `baseline` 检查及至少一次独立审阅。审阅人重点检查真机误控风险、身份校验、依赖与包内内容。作者不能自行代替独立审阅。修复问题或解决冲突后，对新的 head 重新验证和审阅。
3. 尚未推送且无人依赖的本地提交可用 `rebase` 整理。已推送、涉及协作或被依赖的分支用 `git fetch origin` 和 `git merge -m "chore(sync): 同步主线" origin/main` 普通合并同步。禁止强推或重写共享历史。
4. 默认等上游合并后再开发下游。确需堆叠 PR 时以上游任务分支为 base。上游 Squash 后，下游普通合并最新主线，改 base 到 main，核对 `git diff origin/main...HEAD` 只剩下游差异，再跑 CI 和独立审阅。
5. 获得该次合并授权后，核对远端主线、最新 head SHA、检查和未解决意见。默认 **Squash and merge**，沿用规范的 PR 标题。保留全部提交时须在 PR 说明理由并明确授权。完成后核对合并结果与工作区。

```bash
git fetch origin
git switch main
git merge --ff-only origin/main
git status -sb
git rev-parse HEAD origin/main
```

本地钩子检查当前分支、提交标题、暂存内容及推送目标，阻止直接推送 main 和改写已发布标签。建议仓库管理员在 GitHub 设置主线规则，要求 PR、独立批准与 `baseline` 检查，禁止强推和删除 main，并限制版本标签更新。远端实际保护以仓库设置为准。

## 5. 版本、发布与回退

应用采用 SemVer。首版标签按交付名称固定为 `v1.0`，对应应用 `1.0.0`。后续标签使用 `vX.Y.Z`，如 `v1.0.1`。修复递增补丁位，兼容新增功能递增次版本，破坏兼容性递增主版本。标签不可移动、覆盖或重用。

1. 从主线创建 `chore/release-x-y-z`。运行 `npm version X.Y.Z --no-git-tag-version` 同步清单及锁文件。更新变更记录和 `docs/releases/vX.Y.Z.md`，包含兼容性、验证证据、已知限制、迁移与回退方式。
2. 通过发布 PR 的 CI、独立审阅与合并确认。单独确认本次发布授权。只在已快进同步、工作区干净、远端 CI 通过的 main 上打带注释标签。检查远端不存在同名标签，精确推送该标签。
3. 推送正式版本标签后，`Repository checks` 核对离线测试、带注释标签、主线提交和版本一致性，创建含版本说明及实际 SHA 的 GitHub Release。随后自动调用 `Desktop packages`，在 Ubuntu x64、Windows x64、macOS ARM64 和 macOS Intel 上构建。各平台核对包内文件并运行已打包应用的离线模拟。全部通过后才向该标签上传 8 个安装包与 `SHA256SUMS`。安装包只进入 Release 附件，不提交到 Git。普通分支和 PR 不会发布安装包。
4. 核对 GitHub Release、标签提交、目标架构、签名状态、运行结果和 SHA-256。当前没有团队签名证书或 Apple 公证，须在发布说明中列明。不得把自动化模拟写成硬件验收。若打包失败，先查日志，优先重跑同一次运行的失败任务。若需更改应用代码，另发新版本，禁止覆盖旧文件。
5. [Desktop packages](https://github.com/qxu8219-droid/R1pro_2026_console/actions/workflows/desktop.yml) 支持手动运行。留空 `release_tag` 只试打包，产物存为临时 Actions 附件。为已有源码 Release 补发时，从 `main` 运行并填写完整标签，例如 `v2.0.0`。打包流程取自主线，应用源码固定为该标签所指的主线历史提交。上传时跳过摘要一致的已有文件，遇到同名不同摘要立即中止。

```bash
git fetch origin --tags
git status -sb
git rev-parse HEAD origin/main
git ls-remote --tags origin refs/tags/v1.0.1
git tag -a v1.0.1 -m "R1 Console v1.0.1"
node scripts/check-repository.cjs tag v1.0.1
git push origin refs/tags/v1.0.1
git ls-remote --tags origin 'refs/tags/v1.0.1*'
```

回退从最新主线创建 `fix/revert-<topic>`，用 `git revert --no-commit <squash-commit>` 生成反向变更，检查后用 `git commit -m "revert(scope): 说明撤销原因"` 提交，处理后续依赖后按同一 PR 流程集成。撤销 merge commit 前先核对主父提交。回滚现场版本前先停控、确认本体安全和配置兼容，再使用已验证的上一版本。收尾报告写明分支、PR、提交、标签、验证证据及待办事项。
