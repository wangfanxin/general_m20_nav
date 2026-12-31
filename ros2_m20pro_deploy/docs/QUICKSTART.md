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

也可以双击 [install_local_console.cmd](../windows/install_local_console.cmd)。发行版名不同可传参，例如 `.\windows\install_local_console.cmd Ubuntu-22.04`。运行后桌面有「M20 网页控制台」和「M20 录制地图」，两者进入同一个应用。首次无地图时在录制页连接机器狗并同步。示例地图在独立的 `demo-stairs` 目录。本地预览不需要 ROS 或 Docker，机器人不需要开机。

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
3. 确认机上没有其他录制或导航任务，输入新地图名。点「开始录制」会先暂停 NOS 的 `planner.service`，确认停用后再录制。使用遥控器带狗走，不需要切导航模式或接管底盘。开始后连续静止至少 3 秒，等重力对齐、轨迹和点云更新再走。断开 Wi-Fi 后机载录制仍继续，重连可补齐预览。
4. 停稳后点「结束录制并优化回环」。默认保留原始包，录制前可取消。此时仍会临时录包，只有新的地图通过校验并发布后才清理本次包。建图失败时保留录包。原厂规划保持暂停，需要时在「机载状态」恢复。
5. 地图和原包分别保存在 GOS 工作区的 `data/maps` 和 `data/bags`。中间结果在 `m20-bievr/web`、`m20-bievr/results`。笔记本地图与轨迹保存在 `data/sim_outputs/offline-stairs/maps`。展开「地图和录制包」查看大小、点数、时间和同步状态，按需清理。地图清理同时移除本机和机载的已同步 PCD 与附属文件，保留当前选中的图和最后一张图。原始包需要单独选择。旧包重建见[命令行说明](../tools/bievr_mapping/README.md#在-gos-命令行单独重建)。
6. 顶栏选择同步完成的地图，默认是实体体素俯视。点云对照可自由旋转。多层地图可选择「1F · 单层」点起点，切到「2F · 单层」点终点，再点「规划路线」。楼层和剖切只影响显示与拾取，PCT 使用全图连通关系。无需点楼梯口。没有连通通道时检查选点和原始点云，不会跨越断口。

### 已有独立导航工作区的机器狗

如果 GOS 已安装 `m20-mapping-nav/SCAN-Planner-Ros2` 和同级 `m20-bievr`，Windows 入口和 WSL 的 `m20_pc.sh gos` 会优先选用独立工作区。正式数据仍在工作区根目录下的 `data/`。新建导航容器名为 `m20_mapping_nav`。不要同时运行旧容器内的导航程序。

### 从桌面进入机载导航

**遥控器优先**　实机巡检前，先用遥控器选择导航模式并确认 RL(17)。切到常规模式可接管，程序不会抢回控制权。切回导航模式后核对当前位置，重新规划并点执行。AOS 模式上报约每 0.5 秒一次，两次上报之间快速切出再切回可能无法观测。请保持常规模式，确认任务已取消。紧急情况用实体急停。检查时可以在 GOS 导航仓库运行 `bash scripts/m20_gos.sh nav-check-mode`，只读查询当前模式。

1. 选好双端同步的地图，结束桌面仿真，点击「实机模式」。新会话以「仅定位」启动，原厂规划保持原状。已有会话直接重连，保留当前任务与控制权。桌面和 GOS 需要同步更新，旧会话需要结束后重新进入才能使用开关。
2. 启动时保持静止。若机器狗位于别处，点「重定位」，按住实际所在位置，向机头方向拖动并松开。橙色箭头标记发送的初值。保持静止约四秒，等待 BIEVR 完成重力校准和地图匹配。若一直没有实际位姿，核对地图、位置和朝向后重试。
3. 标记途经点和目标，点「规划路线」。桌面已规划的路线会逐点带入机载页。要执行时，用遥控器切换到导航模式并停稳。打开顶部「接管底盘」，程序会暂停并核对 NOS 原厂规划，随后允许接收新路线。点「开始巡检」才会下发。
4. 关闭「接管底盘」会取消旧路线，保留定位。打开「原厂规划」会交还底盘并恢复 NOS 服务，继续定位。切回遥控器常规模式同样会撤销接管，需要再次手动接管并下发新路线。
5. 「停止全部并恢复原厂」会结束巡检、关闭定位和自研导航服务，确认停止后再恢复 NOS 原厂规划。恢复失败时查看提示，必要时从录制页重试。关闭网页、离开 Wi-Fi 或返回桌面均不会停车。

#### 巡检操作

- 普通途经点允许横向或沿路径方向微调，平面偏移上限 60 cm。规划后，地图和列表显示实际经过点，悬停坐标可查看原选点。点击「沿途经过」或「居中」切到「停车检查」再规划，停车位置使用原来点击的 XY。起终点固定。
- 在「平地」「楼梯」中分别设置前进速度上限。默认 0.55 和 0.40 m/s。楼梯速度只应用于机载已核实的上行直段，楼梯转向和下楼仍使用原控制器限制。仿真使用相同选择，现场速度随实际状态变化。
- 执行后机载编辑器保留本次速度、航点和停车顺序，只向 SCAN 下发到下一停车点的路径。中途断开笔记本，机载继续执行当前段。到达检查点后停稳等人点击「继续巡检」。暂停会撤销当前 SCAN 任务并保留进度，继续时会复核当前位置与剩余路径。程序重启后不自动续跑。临时受阻时机载复核通道，原任务仍有效且障碍消失时可继续。连续 12 秒无进展或规划器报告无法通过时，任务结束。
- 若已经切回遥控或中断，点「重规划剩余路线」，核对后再点「开始巡检」。不能靠重新打开控制开关恢复已中断的速度指令。保存的 YAML 保留途经点与检查点，反向后重新校验。使用控制台载入并执行带检查点的路线，旧命令行路径发布器只读 XYZ。
- 「跟随机器狗」让视角跟随定位，平移地图或手动切楼层时退出跟随。「清轨迹」只清屏幕轨迹。填写地点名后可点「记录当前位置」。在顶部「诊断」查看底盘反馈、进程 CPU 和日志。先交还底盘并停稳，可单独重启 BIEVR 定位，保留当前地图和选点。

到 [建图与定位说明](../tools/bievr_mapping/README.md#导航时的地图定位) 核对地图绑定和初始位姿。独立的 BIEVR 工作区要求现场地图有匹配的定位标记。若只想恢复已暂停的 NOS 局部规划，先停稳、结束导航和录制，打开桌面「录制地图 → 连接机器狗 → 机载状态 → 恢复原厂导航」。需要 WSL 预先信任该 NOS 的 SSH 主机指纹。第一次使用会单独询问 NOS 密码，默认保存在 Windows 凭据管理器的 `M20/Planner/user@10.21.31.106`，可取消勾选。清除已存密码会清除 GOS 和 NOS 两个条目。恢复只启动并检查 `planner.service`，不重启底盘、不恢复旧路线，也不会停止正在执行的任务。

## 5　另行部署定位和导航

录制和离线编辑可独立工作。要运行机载导航，先核对 [现场部署与验收](M20_FIELD_DEPLOY.md) 的权限、NOS 原厂规划及网络要求。机载 PCT 构建依赖宿主机的 CMake、g++、GTSAM 开发库和 Boost Serialization。独立 BIEVR 工作区的 `scripts/m20_gos.sh build` 同时执行 `bash tools/pct_preprocess/build_gos.sh`，将 ARM64 优化器和对应的动态库放在 `build/m20_pct_runtime`。更换开发板后重新编译，勿复制 x86 可执行文件。建图组件另按第 3 节更新。以下是 Windows PowerShell 首次部署示例，要求 Windows 能直接访问 GOS、GOS 普通用户具备 Docker 权限、镜像已就绪。部署会同步代码、编译并重载总控，请在无任务时进行。

```powershell
Set-Location D:\m20\general_m20_nav\ros2_m20pro_deploy\windows
.\m20.cmd network
.\deploy_to_gos.cmd -FullBuild
.\m20.cmd gos status
.\m20.cmd web
```

日常使用桌面 18088 入口。8090 是旧版机载管理工具。编辑器和底盘桥接都需要更新并重新编译，原有进程必须结束并重新启动，才会载入新控制逻辑。参见 [PCT 操作与验证](PCT.md) 和[机载录制原理与诊断](../tools/bievr_mapping/README.md)。
