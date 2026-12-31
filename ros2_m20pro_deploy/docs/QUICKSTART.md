# M20 双端快速开始

**新笔记本**先做第 1、2 节。**新机器人**需要第 3 节的机载建图组件。已有 GOS 的 `status` 显示 `available: true` 时可以跳到第 4 节。只想离线看图和编路线，完成第 1 节就够了。

| 运行位置 | 入口 | 负责什么 |
| --- | --- | --- |
| 笔记本 · Windows + WSL | [本地控制台](http://127.0.0.1:18088/) | 录制操作、实时预览、同步地图、分层看图、离线路线与仿真 |
| 机器狗 · GOS 主机 | `m20-bievr/mapper/record.py` | 按需启动 systemd 任务，保存原包、运行 BIEVR、回环、发布新地图 |
| 机器狗 · GOS 导航工作区 | `SCAN-Planner-Ros2` 下的 `scripts/m20_gos.sh` | 8090 总控、8088 在线路线编辑、定位与导航，独立部署 |

下面按 M20 Pro 默认内网编写，GOS 为 `user@10.21.31.104`，Wi-Fi 网关为 `10.21.41.1`。没有绑定热点名称。换机先核对地址、雷达话题、外参和系统时间。录制客户端及其 DDS 配置使用上述地址，改变网段时需相应调整。

## 1　笔记本安装和启动

使用 Windows 10/11、Windows PowerShell、Git for Windows 和 WSL 2 Ubuntu。以 Windows 盘上的 `D:\m20` 为例，在 PowerShell 执行以下命令。先用 `wsl -l -v` 确认发行版名称，没有 Ubuntu 时可先运行 `wsl --install -d Ubuntu` 并完成初次初始化。

```powershell
git clone https://github.com/wangfanxin/general_m20_nav.git D:\m20\general_m20_nav
Set-Location D:\m20\general_m20_nav\ros2_m20pro_deploy
wsl.exe -d Ubuntu -- bash -lc "sudo apt-get update && sudo apt-get install -y git openssh-client python3 python3-numpy python3-yaml ca-certificates"
.\windows\install_local_console.cmd
```

也可以双击 [install_local_console.cmd](../windows/install_local_console.cmd)。发行版名不同可传参，例如 `.\windows\install_local_console.cmd Ubuntu-22.04`。运行后桌面有「M20 网页控制台」和「M20 录制地图」，两者进入同一个应用。第一次打开应能在顶栏选取样例地图。本地预览不需要 ROS 或 Docker，机器人不需要开机。

启动器 [open_local_console.ps1](../windows/open_local_console.ps1) 会复用本机的 18088 服务。更新后如需重新加载 Python 后端，在确认没有未保存编辑后结束旧的离线编辑器进程并重开快捷方式。启动日志在 `data/sim_outputs/local-console.log`。仓库搬家时重新安装快捷方式。`install_desktop_shortcut.bat` 是另一个入口，供已经部署的 8090 机载总控使用。

## 2　从笔记本核对机器狗连接

电脑 Wi-Fi 连接狗自带热点，外网可走网线或 USB 网络。使用启动快捷方式对应的 WSL 发行版。下面的代理只为这一条 SSH 连接指定 Wi-Fi。第一次登录须向设备管理员核对 GOS 主机指纹，匹配后再确认。录制页使用 WSL 已信任的 SSH 主机，Windows 自带 SSH 的信任记录是另一份。

```bash
cd /mnt/d/m20/general_m20_nav/ros2_m20pro_deploy
proxy="powershell.exe -NoProfile -ExecutionPolicy Bypass -File '$(wslpath -m "$PWD/windows/m20_wifi_ssh.ps1")' -RobotHost %h"
gos=user@10.21.31.104
mkdir -p -m 700 "$HOME/.ssh"
opts=(-o "ProxyCommand=$proxy" -o ControlMaster=auto -o ControlPersist=120 -o "ControlPath=$HOME/.ssh/m20-%C")
ssh "${opts[@]}" "$gos" 'uname -m; df -h /var/opt/robot/data; systemctl is-active rsdriver.service'
ssh "${opts[@]}" "$gos" 'cd /var/opt/robot/data/fyp_nav_ws && python3 m20-bievr/mapper/record.py status'
```

在同一个 WSL 窗口保留这些变量，便于下一节传文件。如果最后一条提示文件不存在，继续第 3 节。新设备与旧设备共用相同 IP 时，须重新核对主机指纹，并先清除上台机器保存的 GOS 密码。不要关闭主机指纹检查。

## 3　首次安装机载建图

**机器狗条件**　GOS 为 ARM64，具备 Python 3、systemd、Docker、CPU 4–7 和可用的数据分区。GOS 用户需要可读写工作目录及使用 sudo 的权限。容器使用 ROS 2 Humble 和域 0，订阅 `/LIDAR/POINTS` 及 `/IMU`，录包里的 IMU 名称为 `/m20/imu`。确认没有正在运行的录制、重建或导航任务。已有工作区先备份，尤其是 `data`、`web` 和 `results`。

### 笔记本准备离线包

在第 2 节的 WSL 目录执行。命令使用 Windows 的 `git.exe` 和 `curl.exe` 下载指定提交与 15 个 ARM64 依赖，然后逐个校验 SHA-256。WSL 自身能联网时也可省略 `--windows-network`。

```bash
python3 tools/bievr_mapping/prepare_bundle.py --windows-network --out ../m20-bievr-arm64.tar.gz
scp "${opts[@]}" ../m20-bievr-arm64.tar.gz "$gos:~/m20-bievr-arm64.tar.gz"
```

同名输出已存在时脚本会停止。可使用新文件名，或复用经过验证的包。离线缓存用法为 `--source /path/to/BIEVR-LIO --debs /path/to/deps`，前者是含固定版本的 Git 工作区，后者的文件名见 [清单](../tools/bievr_mapping/deps.sha256)。安装包只含机载源码和构建依赖，无需复制本地凭据或录包。

### 准备 ARM64 容器镜像

在 GOS 上用 `sudo docker image inspect m20-scan-planner:humble-arm64 --format '{{.Architecture}}'` 检查。已有对应的 `arm64` 镜像时跳过本段。如果缺失，在有网络和 ARM64 构建能力的 Docker Buildx 环境中，从 `ros2_m20pro_deploy` 目录执行以下命令。用 WSL Bash 做二进制重定向。

```bash
docker buildx build --platform linux/arm64 -f docker/Dockerfile.m20_humble -t m20-scan-planner:humble-arm64 --load .
docker save m20-scan-planner:humble-arm64 | gzip > ../m20-scan-planner-arm64.tar.gz
scp "${opts[@]}" ../m20-scan-planner-arm64.tar.gz "$gos:~/m20-scan-planner-arm64.tar.gz"
ssh -t "${opts[@]}" "$gos" 'sudo docker load -i "$HOME/m20-scan-planner-arm64.tar.gz"'
```

### 在机器狗 GOS 上编译、测试

用 `ssh "${opts[@]}" "$gos"` 登录 GOS。在 **GOS 主机终端**执行下面的首次安装命令。已有同名目录会停止，不会替换现有机载程序。构建时间较长，保持 SSH 在线或使用机上终端复用器。

```bash
(
  set -e
  ws=/var/opt/robot/data/fyp_nav_ws
  mkdir -p "$ws"/data/{bags,maps,routes,logs}
  mkdir "$ws/m20-bievr"
  cd "$ws/m20-bievr"
  tar -xzf "$HOME/m20-bievr-arm64.tar.gz"
  sha256sum -c mapper/deps.sha256
  sudo bash mapper/gos.sh build
  sudo bash mapper/gos.sh test
  python3 mapper/record.py status
)
```

检查测试通过，状态含 `"ok": true`、`"available": true`，首次安装应为 `idle`。无需常驻打开录制终端。网页发起任务时，GOS 通过 `systemd-run` 启动 `m20-bievr-record`。可用 `sudo journalctl -u m20-bievr-record -n 60 --no-pager` 查日志。退出 GOS 后可用 `ssh "${opts[@]}" -O exit "$gos"` 关闭安装期间复用的 SSH 连接。

## 4　日常录制和地图同步

1. 打开「M20 网页控制台」→「录制地图」→「连接机器狗」。首次在 Windows 凭据窗口输入 GOS 用户密码。该账号的 SSH 和 sudo 使用相同密码。默认勾选「本机记住 GOS 密码」，连接成功后存入当前用户的 [Windows 凭据管理器](https://learn.microsoft.com/en-us/windows/win32/api/wincred/nf-wincred-credwritew)，条目名为 `M20/Recorder/user@10.21.31.104`。
2. 断开、关网页或重启电脑后，再点「连接机器狗」自动使用已保存密码。共用电脑可取消勾选，仅在当前会话登录。取消勾选不会删除旧密码。更换机器或修改密码时点「清除已存密码」，这会断开本地连接，机载任务继续。该选项作用于桌面端的录制与机载连接，终端 SSH、Windows 部署脚本和 NOS 登录独立管理。
3. 确认机上没有其他录制或导航任务。输入新地图名，开始后连续静止至少 3 秒，等重力对齐、轨迹和点云开始更新再走。超出 Wi-Fi 后机载录制仍继续，重连同一任务可补齐预览。结束时停稳并点击「结束录制并优化回环」，等待「已保存」。
4. 顶栏选择同步的 PCD。若尚未显示，点「同步」。机身层默认显示离地 0.45 ± 0.12 米的回波，绿色虚线为录制轨迹。局部地面投影仅供显示。世界原点是建图首帧的机身参考位置，选点使用实际地面 Z，无需设置楼层。地图有倾斜或路线校验失败时应先复查数据。
5. 图和原包分别保存在 GOS 工作区的 `data/maps`、`data/bags`。中间结果在 `m20-bievr/web`、`m20-bievr/results`。笔记本地图与同名 `.bievr.json` 轨迹在 `data/sim_outputs/offline-stairs/maps`。重建和同步均不会自动切换导航地图。

### 已有独立导航工作区的机器狗

如果 GOS 已安装 `m20-mapping-nav/SCAN-Planner-Ros2` 和同级 `m20-bievr`，Windows 入口和 WSL 的 `m20_pc.sh gos` 会优先选用独立工作区。正式数据仍在工作区根目录下的 `data/`。新建导航容器名为 `m20_mapping_nav`。不要同时运行旧容器内的导航程序。

### 从桌面进入机载导航

**遥控器优先**　实机巡检前，先用遥控器选择导航模式并确认 RL(17)。切到常规模式可接管，程序不会抢回控制权。切回导航模式后核对当前位置，重新规划并点执行。AOS 模式上报约每 0.5 秒一次，两次上报之间快速切出再切回可能无法观测。请保持常规模式，确认任务已取消。紧急情况用实体急停。检查时可以在 GOS 导航仓库运行 `bash scripts/m20_gos.sh nav-check-mode`，只读查询当前模式。

1. 在桌面 18088 选择已同步的机载图，点「实机模式」。连接通过 WSL 的 Wi-Fi SSH 转发到机载 8088，不依赖 8090。桌面离线仿真需要先结束。初始位姿默认在建图原点并保持原朝向，需要自定义初始位姿时用 8090 或命令行。
2. 先点「启动空跑」，机载定位和规划会运行，桥接不驱动底盘。机载编辑器按当前定位重新选点，使用同一套净距优先搜索和轨迹优化。核查定位、路线、步态、净空和保护提示。使用「结束导航」停止空跑。
3. 仅在原厂任务已结束、机器人停稳、遥控与急停在手、具备现场安全条件时选择「实机接管」。确认后先核对所选 PCD 摘要及机载空闲状态，再暂停并检查 NOS 的 planner.service。接管成功后仍须在机载编辑器确认执行。若启动不完整，先检查机上状态并结束残留任务，确认空闲后再恢复原厂服务。
4. 关闭网页、离开 Wi-Fi 或返回桌面不会发出停车命令。不要依赖网络急停。重新连接时选「重连已有任务」，不会重复启动或重发航点。结束机载导航后按需使用录制页的「恢复原厂导航」。

到 [建图与定位说明](../tools/bievr_mapping/README.md#导航时的地图定位) 确认地图绑定和初始位姿，再用对应地图启动空跑。独立的 BIEVR 工作区要求现场地图有匹配的定位标记。若只想恢复已暂停的 NOS 局部规划，先停稳、结束导航和录制，打开桌面「录制地图 → 连接机器狗 → 机载状态 → 恢复原厂导航」。需要 WSL 预先信任该 NOS 的 SSH 主机指纹。第一次使用会单独询问 NOS 密码，默认保存在 Windows 凭据管理器的 `M20/Planner/user@10.21.31.106`，可取消勾选。清除已存密码会清除 GOS 和 NOS 两个条目。恢复只启动并检查 `planner.service`，不重启底盘、不恢复旧路线，也不会停止正在执行的任务。

## 5　另行部署定位和导航

录制和离线编辑可独立工作。要运行机载导航，先核对 [现场部署与验收](M20_FIELD_DEPLOY.md) 的权限、NOS 原厂规划及网络要求。机载 PCT 构建依赖宿主机的 CMake、g++、GTSAM 开发库和 Boost Serialization。独立 BIEVR 工作区的 `scripts/m20_gos.sh build` 同时执行 `bash tools/pct_preprocess/build_gos.sh`，将 ARM64 优化器和对应的动态库放在 `build/m20_pct_runtime`。更换开发板后重新编译，勿复制 x86 可执行文件。建图组件另按第 3 节更新。以下是 Windows PowerShell 首次部署示例，要求 Windows 能直接访问 GOS、GOS 普通用户具备 Docker 权限、镜像已就绪。部署会同步代码、编译并重载总控，请在无任务时进行。

```powershell
Set-Location D:\m20\general_m20_nav\ros2_m20pro_deploy\windows
.\m20.cmd network
.\deploy_to_gos.cmd -FullBuild
.\m20.cmd gos status
.\m20.cmd web
```

最后一条保持窗口打开，通过 [机载总控](http://127.0.0.1:8090/) 选择现场地图并启动空跑定位，之后打开 [机载编辑器](http://127.0.0.1:8088/)。局域网能直连时也可用 `http://10.21.31.104:8090/`。如仅 WSL 代理能联网，参照[连接与转发](M20_FIELD_DEPLOY.md)配置路由。8090 与 18088 共用机载 BIEVR 录制管理器。8090 需要机载总控进程具备录制权限和独立的 NOS 登录配置。普通用户请直接使用 18088 入口。

离线编辑生成的路线不自动下发。在线编辑器使用同一张地图，核对定位起点、路线净空和三维剖面后再空跑。无需配置层高、楼梯入口或范围。新版本编辑器和桥接都需要更新并编译。参见 [PCT 操作与验证](PCT.md) 和[机载录制原理与诊断](../tools/bievr_mapping/README.md)。
