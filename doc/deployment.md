# 双端部署

[返回首页](../README.md) · [架构](architecture.md) · [日常操作](operation.md) · [故障排查](troubleshooting.md)

## 准备笔记本

Windows 需要 Git for Windows、PowerShell 和已初始化的 WSL 2 Ubuntu 22.04。首次打开 Ubuntu，完成 Linux 用户和密码设置。下面的命令在 **Windows PowerShell** 执行。

```powershell
wsl.exe --list --verbose
git clone https://github.com/wangfanxin/general_m20_nav.git D:\m20\general_m20_nav
Set-Location D:\m20\general_m20_nav
.\deploy\install.cmd
```

已有克隆时进入实际仓库根目录即可。如果 WSL 发行版名为 `Ubuntu-22.04`，先在当前窗口运行 `$env:M20_DISTRO = 'Ubuntu-22.04'`，再执行安装或更新。

[安装器](../deploy/desktop/install.sh) 检查 Python、NumPy、PyYAML、CMake、Eigen、Boost 和编译器。缺少系统依赖时会请求 WSL 的 sudo 密码。缺少 GTSAM 时会从源码编译固定版本，安装到 `/usr/local`。PCT 优化器和搜索程序保存在 `~/.cache/m20-pct/`。首次构建耗时较长，完成后双击桌面「M20 网页控制台」。

离线运行无需 ROS 2。要在 WSL 终端前台查看启动日志，在仓库根目录执行 `bash deploy/desktop/console.sh 18088`。同一端口只启动一个实例。

## 准备 GOS

| 条件 | 检查方法 |
| --- | --- |
| GOS 为 RK3588 ARM64，机器狗已停稳 | GOS 执行 `uname -m` 应输出 `aarch64`。先从原控制台结束巡检、定位与录图 |
| 系统服务和磁盘可用 | GOS 执行 `systemctl is-active rsdriver.service`、`df -h /var/opt/robot/data` |
| GOS 主机具备 PCT 构建环境 | 需要 Bash、Python 3、CMake、g++、Eigen、Boost Serialization、GTSAM 开发库及其匹配的运行库。用 `ldconfig -p \| grep gtsam` 检查动态库 |
| 容器镜像 | `sudo docker image inspect m20-scan-planner:humble-arm64 --format '{{.Architecture}}'` 应输出 `arm64` |
| 网络和权限 | 使用机器狗自带 Wi-Fi。GOS 为 `user@10.21.31.104`，NOS 为 `user@10.21.31.106`，AOS 为 `10.21.31.103`。GOS 和 NOS 的账号应能以各自登录密码执行对应的 sudo 操作 |

**首次准备镜像**　已有上述 ARM64 镜像可以跳过。镜像缺失时，在有网络且支持 ARM64 的 Docker Buildx 环境中，从仓库根目录执行以下 Bash 命令。Windows 用户可在启用了 Docker 集成的 WSL 中运行。

```bash
docker buildx build --platform linux/arm64 \
  -f deploy/docker/Dockerfile.m20_humble \
  -t m20-scan-planner:humble-arm64 --load deploy/docker
docker save m20-scan-planner:humble-arm64 | gzip > "$HOME/m20-arm64.tar.gz"
```

首次安装可在 **WSL 仓库根目录**执行 `python3 deploy/desktop/update.py --image "$HOME/m20-arm64.tar.gz"`，把镜像和代码一起交给 GOS。镜像内含 ROS 2 Humble。GTSAM 使用 GOS 主机的开发环境，更新器不会改动机载系统的 apt 源。

## 一键部署和日常更新

1. 在笔记本连接狗的 Wi-Fi，必要时保留网线访问 GitHub 和 Debian 软件源。默认热点网关为 `10.21.41.1`。[Wi-Fi 代理](../deploy/windows/m20_wifi_ssh.ps1) 只绑定到机器狗的 SSH 连接。
2. 首次部署直接双击 [update.cmd](../deploy/update.cmd)。第一次连接时核对 GOS 和 NOS 的 SSH 指纹。安装器优先读取已保存的 GOS 凭据，缺少时弹出 Windows 登录框。网页中可以选择是否记住凭据。
3. [笔记本打包器](../deploy/desktop/update.py) 从 Git 跟踪文件中选取机载程序，再按 `slam/prepare_bundle.py` 固定的 BIEVR 提交和 `slam/deps.sha256` 生成依赖包。外部源码和已校验的依赖缓存在 WSL 的 `~/.cache/m20-bievr/`，同版本再次更新可离线打包。现场地图、凭据和本机编译目录都不随包发送。
4. [GOS 安装器](../deploy/gos/apply.sh) 检查任务状态，编译 ARM64 PCT 优化器，在隔离容器内构建 BIEVR 与 ROS 2，测试通过后切换程序。保持连接，直到显示 `M20 update complete`。安装不会发起巡检或接管底盘。
5. 重新打开桌面控制台。到录图页核对连接及地图同步状态。实机页使用新的机载命令路径，旧布局的机器狗需要先完成本次更新。

后续拉取代码请在 **PowerShell 的仓库根目录**执行下列命令。若克隆有多个远端，先用 `git branch -vv` 确认跟踪的是 `general_m20_nav` 的主分支。

```powershell
git pull --ff-only
.\deploy\install.cmd
.\deploy\update.cmd
```

仅更新桌面时执行前两行。启动器会复用已打开的本地进程。需要换载新版后端时，先结束任务并关闭本地旧进程，方法见[排障](troubleshooting.md)。

## 目录与持久化

机载工作区为 `/var/opt/robot/data/fyp_nav_ws`。下表的机载路径相对此目录。

| 位置 | 内容 |
| --- | --- |
| WSL `~/.local/share/m20/maps/` | 桌面同步地图与附属文件。空目录首次进入时加入示例 |
| WSL `~/.local/share/m20/routes/` | 离线 YAML 路线 |
| WSL `~/.local/share/m20/console.log` | 快捷方式启动的后端日志 |
| GOS `data/maps/`、`data/bags/`、`data/routes/`、`data/logs/` | 正式地图、原包、路线、运行日志 |
| GOS `m20-bievr/` | 录制任务、建图和定位二进制，含 `web/` 与 `results/` |
| GOS `m20-mapping-nav/SCAN-Planner-Ros2/` | 导航代码与机载构建结果，容器内挂载为 `/ws/SCAN-Planner-Ros2` |

### 机器专用参数

笔记本读取 `~/.config/m20/`，GOS 读取 `data/`。两端都可加载 `footprint.json` 和 `walking-envelope.json`。前者记录行走外廓半宽、规划半宽和实时检查半宽，后者记录动态净空。按实际机器人核验两端内容。脚本保留机上已有的 `mapper/m20.yaml`，已有定位地图与这份标定的文件摘要绑定。改变标定后需生成匹配的新地图。

## 开发验证

以下命令在 **WSL 仓库根目录**执行。只生成部署包的命令不会连接机器狗。缺少网络时可以追加 `--source /路径/BIEVR-LIO --debs /路径/ARM64依赖目录`。前者应含指定的 Git 提交，后者包含 `slam/deps.sha256` 中对应文件名的 deb 包。

```bash
python3 deploy/desktop/update.py --pack-only "$HOME/m20-$(date +%s).tar.gz"
```

需要本地验证 ROS 时使用 Ubuntu 22.04、ROS 2 Humble 与 [Dockerfile 依赖列表](../deploy/docker/Dockerfile.m20_humble) 中的开发包。测试在本机隔离的 ROS 域中执行。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=115
BUILD_TESTING=ON bash deploy/gos/build.sh
source install/setup.bash
colcon test --base-paths m20 scan_planner --return-code-on-test-failure
colcon test-result --verbose
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  deploy/gos slam/test_record.py pct/preprocess/test_*.py
```
