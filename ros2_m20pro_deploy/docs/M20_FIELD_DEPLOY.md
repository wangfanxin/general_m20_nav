# M20 自带热点、建图与多层规划

适用分支 `main`。详细原理和测试结果见[数据管线](M20_PIPELINE.md)。机载实时 BIEVR 已做原速历史回放、静止采集和行走录制。机身层按地面上方 0.45 ± 0.12 米显示回波。单层地图有匹配的建图轨迹且地面拟合可靠时，预览跟随局部地面。该显示不改变原始点云、楼层标定或规划参数。

首次安装从 [双端快速开始](QUICKSTART.md) 进入。

## 桌面录制入口

双击 Windows 桌面「M20 录制地图」进入[控制台的录制视图](http://127.0.0.1:18088/record)，也可在「M20 网页控制台」顶栏选择「录制地图」。录制时实时运行 BIEVR-LIO，结束后执行四自由度回环。查看[录制与重建步骤](../tools/bievr_mapping/README.md)。该入口不依赖 8090，无需启动导航。下文的 8090 总控仍使用旧版 Super-LIO 建图。单独运行 `demo-stairs` 默认只启用离线编辑。

## 1　电脑同时连狗和互联网

此前的本地勘查记录显示，AOS 通过 wlan0 提供热点。电脑加入后通常取得 `10.21.41.x`，机器人三块板在另一个网段。厂商指南给出的热点示例为 `CA9B_NO.<序列号>_5G`，也有 `_24G`。实际 SSID、地址、网关、账号以当台设备为准，不把原设备序列号写入代码。

```text
Windows / WSL
  ├─ 内置 Wi-Fi → M20 热点 → 网关 10.21.41.1 → 10.21.31.0/24
  │                                          ├─ AOS .103 运动控制与状态
  │                                          ├─ GOS .104 SSH、8090 总控、8088 编辑器
  │                                          └─ NOS .106 原厂 planner.service
  └─ USB 手机共享 / 网线 / 第二块 Wi-Fi 网卡 → 默认路由 → 互联网
```

推荐内置 Wi-Fi 连狗，手机开蜂窝数据并用 USB 共享网络给电脑。确认手机没有跟着连狗的 Wi-Fi。另一个选项是电脑接网线，或 USB 无线网卡连办公 Wi-Fi。WSL 虚拟网卡不能独立提供互联网。如果只有一条没有上游的热点链路，改路由无法获得外网。电脑能联网也不代表给机器狗共享了互联网。

先接好两条链路，在 **Windows PowerShell** 检查。Wi-Fi 路由由 Windows 管，代码开发和 ROS 2 仍使用 WSL。

```powershell
Set-Location D:\m20\general_m20_nav\ros2_m20pro_deploy\windows
.\m20.cmd network
```

核对网关和接口后，在同目录的管理员 PowerShell 执行临时分流，再检查两边是否都通。

```powershell
.\m20.cmd hotspot-route
.\m20.cmd network
Test-NetConnection 10.21.31.104 -Port 22
Test-NetConnection github.com -Port 443
```

- `network` 只读。`hotspot-route` 按实际地址找唯一接口，补充机器人专用 IPv4 /24 路由。若另一路默认出口优先级不足，只提高热点默认路由的 metric。发现已有冲突路由会停止。脚本不配置网桥、ICS、DNS 或永久路由。用于临时路由的 ActiveStore 在重启后失效，重连后重新检查。
- 检测到其他默认路由并不能证明它能上网。若有 VPN、地址重叠、域名解析失败，先看 `Get-NetIPConfiguration` 和 `Get-NetRoute -AddressFamily IPv4`。单独验证互联网与 GOS，避免边走边调网络。
- Windows 可用 `M20_GATEWAY`、`M20_ROBOT_NETWORK`、`M20_GOS_HOST`、`M20_NOS_HOST`、`M20_SSH_USER` 覆盖默认值，WSL 则用 `M20_GOS_HOST`、`M20_NOS_HOST`、`M20_GOS_USER`、`M20_NOS_USER`。PC 侧地址覆盖仅决定管理连接。
- 若板卡内网也变了，在 GOS 总控的启动环境单独配置 `M20_GOS_DDS_IP`（本机 DDS 接口，默认 10.21.31.104）、`M20_AOS_HOST`（默认 10.21.31.103）、`M20_BASIC_SERVER_PORT`（默认 30001）及 `M20_NOS_HOST`。仅更换热点名称不需要改这些值。
- 页面面向可信机器人局域网，未配置网页登录或公网访问。若只有 SSH 可用，在 Windows 执行 `.\m20.cmd web` 并保持窗口打开，访问 `http://127.0.0.1:8090`，两端口都会转发。

### 无管理员权限时从 WSL 走机器狗 Wi-Fi

如果网线能上网、热点已经连接，但 `hotspot-route` 提示拒绝访问，可用 OpenSSH 的 `ProxyCommand`。下面的 PowerShell 脚本只为这条 SSH 连接选择热点网卡，保留系统默认路由。WSL 需要能运行 `powershell.exe`。默认热点网关为 `10.21.41.1`，可在代理命令中加 `-Gateway <实际地址>`。

```bash
cd /mnt/d/m20/general_m20_nav/ros2_m20pro_deploy
proxy="powershell.exe -NoProfile -ExecutionPolicy Bypass -File '$(wslpath -m "$PWD/windows/m20_wifi_ssh.ps1")' -RobotHost %h"
gos="${M20_GOS_USER:-user}@${M20_GOS_HOST:-10.21.31.104}"
ssh -o "ProxyCommand=$proxy" "$gos" 'uname -m && df -h /var/opt/robot/data'
```

服务启动后，若使用此方式访问网页，在 WSL 保持以下转发命令运行，浏览器访问 `http://127.0.0.1:8090`。这条命令不会启动机载服务。

```bash
ssh -o "ProxyCommand=$proxy" -o ExitOnForwardFailure=yes -N \
  -L 127.0.0.1:8090:127.0.0.1:8090 -L 127.0.0.1:8088:127.0.0.1:8088 "$gos"
```

此设置仅对带 `-o "ProxyCommand=$proxy"` 的 SSH 命令生效。直接执行 `m20_pc.sh sync-code` 或双击 Windows 启动器仍需正确的系统路由。请先核对远端路径和已有容器的挂载，避免覆盖另一份工程。

## 2　现在即可离线预览

在 WSL 执行以下命令，Windows 浏览器访问 [离线编辑器](http://127.0.0.1:18088)。不需要连接机器狗。

```bash
cd /mnt/d/m20/general_m20_nav/ros2_m20pro_deploy
./scripts/m20_pc.sh demo-stairs 18088
```

程序把样例复制到 `data/sim_outputs/offline-stairs/`，与现场目录分开。可以用两张地图检查不同功能。

- 默认打开 `stair_new2_204719.pcd`，取自历史提交 `6f8fedb`。切层查看 3D、高程、楼梯间和入口，跨层选点后点「一键联通多层路径」。旧图部分通道被静态检查拒绝，保留拒绝原因。
- 切换至 `sim_switchback.pcd`，展开「导出/载入 YAML 路线」，选择 `sim_up.yaml` 或 `sim_down.yaml` 后载入。这是 `sim_m20_landing.py` 生成的两层折返楼梯，可对比上下行的 29 个航点和高程剖面。两条样例仅供离线使用。

需要查看现场图时使用 `./scripts/m20_pc.sh editor <地图名.pcd> 18088`。重新启动前用 Ctrl+C 关闭旧进程。

## 3　首次上机

**先只读确认。** 记录目标机型号、序列号、系统和固件，核对三块板的角色，确认 NOS 当前是否有任务，检查 GOS 磁盘和既有程序、镜像及挂载。若已有同名工作区，先备份源代码、编译产物和现场数据。在空闲状态使用干净的代码目录与构建目录，避免旧版已删除的脚本或安装产物残留。保留 `data/`。以下示例按默认账号和地址书写。

```bash
ssh user@10.21.31.104 'uname -m && df -h /var/opt/robot/data && systemctl is-active rsdriver.service'
ssh user@10.21.31.104 'docker ps -a && docker image inspect m20-scan-planner:humble-arm64 --format "{{.Architecture}}"'
ssh user@10.21.31.106 'systemctl is-active multicast-relay.service planner.service'
```

GOS 需要可用的 ARM64 Humble 镜像、Docker、足够磁盘和对应挂载。确认雷达合并输出、IMU、时间基准、ROS_DOMAIN_ID 和机身外参。若缺镜像，先在有网络和构建条件的环境准备镜像，参考 `scripts/m20_pc.sh build-arm64-image` 和 `push-arm64-image`。此步骤不改原厂网络、固件或开机服务。

**权限与身份。** 总控运行在 GOS 普通用户下，须有 Docker 使用权限。GOS 到 NOS 需能通过 SSH 查询和切换 `planner.service`。可用已有 SSH 密钥和该服务的非交互 sudo 权限。若设备需要口令，由 GOS 启动环境提供 `M20_NOS_PASSWORD`，sudo 口令不同时另设 `M20_NOS_SUDO_PASSWORD`。可选的 systemd 服务读取 `/etc/m20-hub.env`，仅允许管理员读取该文件。不要把口令写入仓库。Windows 到 GOS 与 GOS 到 NOS 是两段独立连接。

**确认具备条件后再部署。** WSL 路径如下。同步需要两端的 rsync，不包含本地地图和样例。第一次全量编译，切勿只更新网页。已安装 systemd 总控的机器应使用对应服务重启，避免重复启动。

```bash
cd /mnt/d/m20/general_m20_nav/ros2_m20pro_deploy
./scripts/m20_pc.sh sync-code
./scripts/m20_pc.sh gos build
./scripts/m20_pc.sh gos check 5
./scripts/m20_pc.sh gos check-chassis 5
./scripts/m20_pc.sh nos-planner status
./scripts/m20_pc.sh gos hub-start
```

Windows 的备选入口为 `windows\deploy_to_gos.cmd -FullBuild`。部署后可双击 `windows\启动M20控制台.bat`，或直连 [GOS 总控](http://10.21.31.104:8090)。启动器检查 `mapping-nav` 标记。仅传代码不会清理旧部署目录。若当前账号无后台 sudo 权限，可由操作员在 GOS 前台安装可选的 `scripts/install_gos_hub_service.sh`，普通运行不需要自启。

## 4　多层采图、标定与路线

1. 在可控、清空的场地确认遥控、实体急停、机身实际高度与传感器。总控选择建图，给地图取唯一英文名，如 `building_a_01`。默认 lite 只录 IMU 和里程计，首轮需要离线复盘原始点云时可选 raw，并先检查容量。
2. 建图时 GOS 导航停止，NOS 原厂规划恢复。先静止，日志显示 `Map init done` 后用遥控采图。需在已确认人机安全、手动可通行的条件下连续覆盖各层、楼梯口和平台，最后点「结束建图并保存校验」。同一次采集保持一张三维图。检查 PCD、层高、楼梯重影和漂移。
3. 在定位与规划中选现场 PCD，优先空跑。初值为 world 系机身 `x,y,z,roll,pitch,yaw`，单位米、度。在建图原点启动可留空。换位置或楼层后重新设置，核对位置、朝向和地面高度。检查定位持续更新，特别留意 XY 重叠的楼层。
4. 分别标定 1F↔2F、2F↔3F。框住整个梯段及平台，排除相邻通道，核对上下入口、地面 Z 和标定框高度。保存后复查地图同名 JSON。楼层识别、自动建议的楼梯范围都需要人工复核。
5. 按行进顺序分层选点，联通后核对 3D、剖面、转角、净空、坡向和通道校验。路线可另存 YAML，反向路线重新检查。报告失败时复核实际点云和标定。禁止绕过检查直接用旧图发车。
6. 空跑时检查局部样条、桥接状态、步态目标、停车和急停。实体静止时空跑不能证明全程可达。实车测试应从隔离平地短直线、停走、接管、转弯逐项开始，确认刹车与急停后才考虑有保护的单段楼梯，最后验证上下行和多层连续路线。
7. 实车模式会停止并复核 NOS 原厂规划。手动确认导航模式、RL(17)、遥控与实体急停就绪。先确定没有其他速度发布者，再发新路线。停止后检查 GOS 输出停止与 NOS 恢复。网络中断或浏览器关闭不会保证停车，紧急情况使用实体急停。

### 预览、步态与掉线

- 1F、2F、3F 默认「建筑平面」。浅色显示地面轮廓，深色表示估计墙线，紫色表示楼梯走向。中低回波可单独叠加，按「切片点云」复核。未扫到、被过滤或难以拟合的部分可能留白，图上空隙不能当作门洞或安全通道。标定入口或框定时显示实际楼梯框。
- 「3D 分层预览」默认「建筑模型」，拖动滑条调整示意墙高。单层显示楼梯投影，整栋及单独楼梯视图展示标定中线的高差。带宽、分格、墙高和墙厚为示意，不能用于测量。排查障碍时切换「实体体素」或「点云对照」并关闭去顶和去杂点。这些操作不修改地图。
- 平地使用自主导航平地步态 `0x3002`。进入标定范围时先停稳，切换至楼梯步态 `0x3003` 并等反馈，出区后恢复平地。整个过程保持导航使用模式和 RL(17)。标定范围要覆盖入梯前的平整准备区及出口平地，避免在台阶上切步态。
- 总控「直梯上行」默认 0.40 m/s，仅在符合[踏面判定](STAIR_TERRAIN.md)和制动条件的直线上楼时启用。首轮实机验证可选「保守 0.15 m/s」或传 `--stair-up-vx 0`。平台、下楼、转向和未满足提速条件时维持 0.15 m/s 前进上限，保护条件可使输出归零。
- 路线已由 GOS 接收后，电脑断开 Wi-Fi 或关闭网页不会撤销任务。失联时无法确认网页急停，必须保留现场遥控与实体急停。若断在发送过程中，重连后核对任务状态再决定是否重发。机内定位、传感器、AOS 反馈中断或重启后的恢复需重新核查，不能按电脑掉线处理。

### 校时与复核

1478 的 NOS 用系统时钟驱动两个 PTP 网口，AOS、GOS 跟随。其他设备先查看 `ps -C ptp4l,phc2sys -o args=` 核对[同步方向](https://www.linuxptp.org/documentation/phc2sys/)。冷启动后用 `date -u` 对照可信 UTC，检查主板 `/sys/class/rtc/rtc0/date` 和 `time`，再看三板 `journalctl -b -u phc2sys -u ptp4l -o short-monotonic -n 30`。从板应稳定在 s2 且误差收敛。板间同步正常也可能整机日期有误。

大幅校时需停稳并结束任务。导航运行中若出现 `clock_step_restart`，先复核时钟和传感器时间戳，再重启定位与规划并核对位姿。若彻底断电后日期再次回退，检查 NOS 的 RTC 后备供电及启动时写时间的服务。

## 5　数据去向和故障定位

| 现象 | 先看哪里 |
|---|---|
| 能上网但打不开控制台 | 机器人 /24 路由、SSH、8090 总控和 8088 编辑器分别检查。WSL 与 Windows 的 SSH 配置独立。 |
| 建图不初始化 | `gos check 5` 和 `gos logs step0`，检查 /LIDAR/POINTS、/m20/imu 与静止初始化。 |
| 定位错层或急跳 | 停止执行，复核初始机身 Z、先验地图、机身高度、时间戳和 /lio/odom。 |
| 规划成功但无法下发 | 查看静态错误、桥接状态、标定回读、起点楼层、使用模式、急停和步态。`gos logs step1` 可查日志。 |
| 回收数据 | GOS 默认根目录 `/var/opt/robot/data/fyp_nav_ws/data/`，含 maps、routes、bags、logs。WSL 使用 `./scripts/m20_pc.sh pull-map <名称.pcd>`、`pull-routes` 和 `pull-bag <名称>`。 |

直接调用 `gos nav-live` 不会代办 NOS 互斥检查。首次实机评估使用总控。未授权或未确认场地条件时保持空跑。
