# R1 Console

适配星海图 R1 Pro 2026 的独立桌面控制台。此版本已在 Ubuntu 22.04 上进行桌面测试，在指定真机上只读验证了 SSH、ROS 2 状态、四路相机和模型读取。**真机运动和物理制动尚未验收，首轮必须由现场人员看护。**

[首版 v1.0](docs/releases/v1.0.md) · [操作卡](docs/操作卡.md) · [开发与发布规范](CONTRIBUTING.md) · [变更记录](CHANGELOG.md)

![R1 Console 离线模拟界面](docs/simulator.png)

*图中为本地模拟器生成的状态，未连接机器人。*

## 给同事使用

公开 Release 提供源码。团队从对应标签构建并验收安装包后，按系统选择一个包，同时提供 [操作卡](docs/操作卡.md)、[配置模板](configs/robot.example.json) 和 `SHA256SUMS`。客户端无需另外安装 ROS、Python 或 Node.js。

| 系统 | 文件 | 打开方式 |
| --- | --- | --- |
| Ubuntu x86_64 | `R1-Console-1.0.0-linux-amd64.deb` | 用系统软件安装器打开，安装后从应用菜单打开 R1 Console |
| Ubuntu x86_64 | `R1-Console-1.0.0-linux-x86_64.AppImage` | 保留执行权限后直接打开，需系统支持 FUSE |
| Windows x64 | `R1-Console-1.0.0-win-x64.zip` | 完整解压后运行 `R1 Console.exe`，保留同级文件 |
| macOS · Apple 芯片 | `R1-Console-1.0.0-mac-arm64.zip` | 解压后打开 `R1 Console.app` |
| macOS · Intel | `R1-Console-1.0.0-mac-x64.zip` | 同上 |

本次是内部试用构建。Windows 包未签名。Mac 包只做 ad hoc 签名，未使用 Apple Developer ID 或公证。两者在 Ubuntu 上交叉打包，尚未在目标系统实测，系统策略可能阻止运行。正式分发前请使用团队证书在对应平台构建、签名、验收。不要关闭系统安全防护。

若 Ubuntu 不支持 FUSE 挂载，可以在 AppImage 文件所在目录使用解包运行模式。

```bash
APPIMAGE_EXTRACT_AND_RUN=1 ./R1-Console-1.0.0-linux-x86_64.AppImage
```

## 配置设备

模拟练习无需配置。需要连接真机时，将 [robot.example.json](configs/robot.example.json) 复制为 `robot.json` 并填入本地实际值。模板中的示例地址和指纹占位符不能用于连接。只允许以下三个字段。

| 键 | 内容 |
| --- | --- |
| `host` | 机器人 IPv4 地址 |
| `username` | 已获授权的机器人 SSH 用户名 |
| `pin` | 由设备管理员通过可信渠道核实的 Ed25519 主机公钥 SHA-256 指纹，含 `SHA256:` 前缀，不含末尾等号 |

管理员可在设备本机以 `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub -E sha256` 查看指纹。不要把首次联网返回的未知指纹直接当作可信值。配置文件只应允许受信任的本机用户修改，禁止保存密码或私钥。

| 运行环境 | 配置文件 |
| --- | --- |
| Windows | `%APPDATA%\R1 Console\robot.json` |
| macOS | `~/Library/Application Support/R1 Console/robot.json` |
| Ubuntu | `~/.config/R1 Console/robot.json`，设置了 `XDG_CONFIG_HOME` 时使用该目录下的 `R1 Console/robot.json` |
| 源码开发 | 优先读取 `configs/local/robot.json`，缺失时才尝试用户目录 |

修改后重启。配置文件缺失、格式不符或指纹校验不通过时拒绝 SSH。开发目录中的配置无效时不会回退连接另一台设备。

## 如何连接

1. 可以先进入 **模拟练习**，练习方向键、机械臂步进和退出控制。模拟数据只在本机内存中变化，不连接 SSH，也不模拟动力学、碰撞或关节行程。
2. 退出模拟后选 **连接机器人**，核对本机配置的设备地址和账号。端口为 22，密码仅用于当次 SSH 登录，应用不将密码写入文件、设置或操作记录。换 IP 后仍要求匹配同一已绑定的主机密钥。
3. 登录后自动订阅反馈，默认只读。打开 **设备诊断** 核对电量、底盘故障、HDAS、遥控器模式、关节角和反馈时间。**相机画面** 可在头部左目、头部右目和左右腕间切换，每次仅解码一路，最多 6 帧/秒。画面有延迟，现场观察优先。
4. 连接后，**三维视图** 会自动读取机器人 SDK 中的 `r1pro_2026.urdf` 和 46 份 STL，约 32 MiB。加载时保持只读。显示 **关节同步** 表示躯干、双臂和夹爪正按反馈更新，底盘固定在视图原点。切换相机不重复下载。反馈过期会冻结姿态，连接关闭会清空实机模型。读取失败可在只读状态重试。外观示意和实时视图均不能用于避碰。
5. 真机使用前请阅读[操作卡](docs/操作卡.md)。机器人上的原有 Web 控制台、VR 遥操作、导航或其他控制程序不得同时操控。软件停控只针对本应用当前持有的会话。

## 精细运动与反馈

进入操控台后，在左侧的 **关节反馈** 切换左臂、右臂或躯干。每行显示当前角度、限位和当前位置。鼠标悬停可看距限位的角度，余量小于 5° 时显示感叹号。左右臂分别 7 轴，躯干 4 轴只读。限位取自设备 URDF，机械臂还受本版内置范围约束，两者取交集。缺失的角度或限位显示为横线。反馈约每秒 10 次。

- **底盘 → 按住移动** 保留原有鼠标与键盘操作。松开请求零速。
- **底盘 → 距离步进** 输入 10–300 mm 的整数，单击前、后、左、右之一。此模式不响应移动快捷键。运动中显示按速度反馈积分的估算距离。系统使用带时间戳的实际速度反馈进行加减速与停车判定，检查时钟偏差、反馈超时、横移、偏航、停滞和越程。轮滑、速度偏差和执行延迟会影响实际距离。它不依赖定位服务，不保证毫米级定位精度。
- **机械臂** 选择手臂、关节和 1°、2° 或 5°。七次多项式将速度、加速度和加加速度在起点及终点降为零。规划上限为 0.15 rad/s、0.5 rad/s² 和 2.5 rad/s³。控制循环延迟时不会跳过中间步追赶进度。轨迹下发后使用新反馈确认停稳。
- **末端** 选择手臂并输入 1–20 mm 的整数，单击方向。以底盘 `base_link` 为参考系，X 正向为前，Y 正向为左，Z 正向为上。以当前姿态为起点，使用带关节限位权重的阻尼最小二乘法求解七关节目标，约束目标朝向，躯干保持不动。若单次任一关节需调整超过 5°、接近奇异位形、越限或反馈异常，将拒绝或中止。目标之间用关节空间插值，末端路径可能略有弧度。请确认整条手臂的活动范围安全。
- 所有步进互斥，执行中可用 **停止控制** 或 Esc 退出控制。真机运控仍需现场验收。模拟练习中，末端仅演示坐标变化，静态外观不代表关节运动。

机器人端的末端求解需要 NumPy 和匹配的 SDK 关节链。计算依赖缺失只禁用末端步进。客户端不需要安装 NumPy。测试环境与精度边界见[精细运动验证记录](docs/precision-motion.md)。

## 通信与限制

- Electron 在本地加载打包资源，渲染进程使用沙箱与上下文隔离。预加载脚本只暴露限定操作。主进程通过 SSH 运行本应用自带的 Python 程序，标准输入输出传递控制和反馈。没有网页后端、浏览器登录、额外监听端口或常驻部署，不改机器人原控制台和启动项。
- 当前支持的型号标识为 `/opt/galaxea/body/ROBOT_NAME` 中的 `R1PRO`，从 `~/galaxea/sdk/package_info.txt` 识别 SDK 2.4.0。使用 ROS 2 Humble、Fast DDS、域 0 和机器人现有 `/opt/galaxea/find_server/super_client_profile.xml`。需要机器人上的 HDAS、moca_adapter、发现服务及相应传感器已运行，程序不会自动启动它们。
- 校验主机指纹、型号、SDK 和 ROS 控制条件。检查已发现的 HDAS 和 moca_adapter 是否唯一，遥控器是否处于模式 5、反馈是否有效、底盘和双臂是否静止、有无故障及其他活跃指令。在机器人上用 Linux 抽象 Unix 套接字互斥。同一时刻仅一个本应用会话能持有控制。其他 ROS 程序不遵守这把锁。Humble 无法始终识别指令来源，程序用已发送消息做短时回声匹配。同值制动消息尤其难区分。仍需现场协调控制权。
- 机器人端限速并执行互锁。使能后桌面端约每 80 ms 续发一次，远端以 50 Hz 刷新底盘命令。350 ms 无续发或状态时间戳超过 450 ms 会触发停控流程。遥控器切换、反馈超时、外部活动、退出或断线时也会尝试停控。停控会重复约 200 ms 发送零速和制动请求，关节步进被中断时在反馈可信的条件下请求保持。超时值是软件判定阈值，无法保证实际停车时间。系统卡死、强制杀进程或硬件故障时软件保护可能失效。
- 只在使能后向 `/motion_target/` 下的 `target_speed_chassis`、`brake_mode`、`target_joint_state_arm_{left,right}` 和 `target_position_gripper_{left,right}` 发布。底盘制动请求只在零速时锁轮，没有物理刹车状态回读。躯干仅监测。没有自动避障、碰撞规划、导航、回零或远程上电。
- 模型网格按需从真机读取。应用不将图像、模型、反馈或密码写入日志文件。操作记录只在本次运行中保留。手动导出的文件包含本机请求和停控原因，按团队内网资料管理。

## 如何判断停控原因

先看连接状态和常驻提示。退出控制、拒绝单次动作和断开 SSH 分别处理。切换到操作记录页会主动停控，先在操控台查看提示即可。

| 现象 | 含义和处理 |
| --- | --- |
| 末端请求未执行，保持使能 | 请求在启动前被拒绝。可能是目标过近限位、奇异、单关节变化超过 5°、未收敛、求解超过 12 ms 或桌面端确认指令未发出。未发布这次手臂目标，也不会重试。确认现场安全后再决定是否调整目标 |
| SSH 在线，当前只读 | 连接仍在。失焦、最小化、锁屏、离开操控台、按 Esc、控制源冲突或其他保护条件均会停控。先查明原因并现场确认安全，再手动申请控制 |
| 等待停控确认 | 界面停止发送运动请求，等待机器人明确返回只读。此时不能根据界面推断真机已停稳 |
| SSH 已断开 | 连接、远端进程或反馈通道失效。现场确认停车后再检查网络和 SDK |

仅在尚未启动本次动作、机器人静止、反馈与心跳有效、控制权和全部校验仍通过时，才允许保留使能。求解结果过期、复核超过 20 ms、姿态异常、动作中反馈超时或轨迹偏差仍会触发保护。机器人端控制循环延迟超过 100 ms 会停控。界面超过 550 ms 未处理反馈会先停控并冻结显示，主进程连续 1.5 秒收不到已建立会话的状态包才按通信超时断开。运动请求 700 ms 未获确认也会请求停控。连接恢复不会自动使能。

## 本地开发与验证

参与开发请先读 [AGENTS.md](AGENTS.md) 和 [CONTRIBUTING.md](CONTRIBUTING.md)，从最新主线建立短分支。首次克隆且没有自定义 Git 钩子时，执行 `npm run hooks:install`。项目使用 Node.js 24 或 26、npm 和 Python 3，依赖由锁文件固定。

```bash
npm ci
python3 -m pip install numpy==1.26.4  # 完整离线运动学测试需要，建议使用虚拟环境
npm start
```

仅浏览界面可用 `npm run dev`，只绑定本机。SSH 仅在桌面应用中启用。

```bash
npm run build
npm test
npm run test:ui
```

前两项检查类型、前端构建、SSH 传输与纯模拟安全测试。桌面测试需要图形会话，仅进入模拟练习。可选的 ROS 2 集成测试需在本机安装 Humble，脚本限制回环、独立域及随机测试话题前缀，不连接真机。

```bash
source /opt/ros/humble/setup.bash
python3 -B tests/ros_loopback.py
```

运行 `npm run package` 构建当前系统默认安装包，输出在 `release/`。GitHub Actions 提供手动跨平台构建流程。发布标签会触发公开源码发布，参阅[版本与回退规则](CONTRIBUTING.md)。更换设备或重刷系统时先核对新公钥、SDK、话题和关节限位，再更新本地配置。

### 参考

型号与关节控制依据星海图 [R1 Pro 2026 规格](https://docs.galaxea-dynamics.com/R1Pro/docs/2026/)、[驱动接口](https://docs.galaxea-dynamics.com/R1Pro/docs/2026/software_interface/r1pro_driver/)、[运控接口](https://docs.galaxea-dynamics.com/R1Pro/docs/2026/software_interface/r1pro_motion_control/)、[示例代码](https://docs.galaxea-dynamics.com/R1Pro/docs/2026/development/r1pro_sample_code/) 和本机 SDK 的 URDF。现场人员应阅读[快速开始与物理急停](https://docs.galaxea-dynamics.com/R1Pro/docs/2026/getting_started/quick_start/r1pro_quick_start/)和[遥控器指南](https://docs.galaxea-dynamics.com/R1Pro/docs/2026/getting_started/controller/r1pro_controller_guide/)。
