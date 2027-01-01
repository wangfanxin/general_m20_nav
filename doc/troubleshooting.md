# 故障排查

[返回首页](../README.md) · [部署条件](deployment.md) · [操作顺序](operation.md)

## 桌面控制台

| 现象 | 怎么查 |
| --- | --- |
| 快捷方式启动失败 | 在 PowerShell 运行 `wsl.exe -l -v`，核对发行版名和版本。进入仓库重新运行 `.\deploy\install.cmd`，检查最后一屏构建日志 |
| 页面还是旧版 | 先确认没有未保存的本地路线，查看下方 WSL 命令。确认进程属于本项目后用 `kill -TERM 进程号` 结束该本地服务，再双击快捷方式并刷新网页 |
| 地图列表没有实测图 | 进入录图页连接 GOS，检查发布结果、文件大小及同步状态。示例只在桌面地图目录为空时加入 |
| 缺少优化器 | 查看 `~/.cache/m20-pct/navigation/planner-v1 --version`。安装依赖后在仓库运行 `bash pct/preprocess/build_planner.sh`，核对输出含 GPMP 和 OSQP |
| 规划提示通行面不连续 | 在点云对照中核对楼梯踏面、平台、上方净空和两端选点高度。能看到楼层不等于存在连续通道。先换到同一片地面试规划，必要时补扫断口 |

在 WSL 中查看本机进程和端口。

```bash
ss -ltnp 'sport = :18088'
pgrep -af 'map_route_editor.py'
tail -n 60 ~/.local/share/m20/console.log
```

## 连接或部署失败

- 先确认狗已开机，Windows 已连接机器狗热点并取得 `10.21.41.*` 地址。GOS 和 NOS 使用不同的 SSH 会话，能读电量并不代表能操作 NOS 的原厂规划。
- 如果提示主机指纹不一致，先核对当前连接的是哪一台机器。确认设备和指纹后再更新 WSL 的 `~/.ssh/known_hosts`。密码变更时可在录图页清除已存密码，重新连接。
- 下载依赖失败时检查笔记本外网。已备份固定依赖的环境可以从 WSL 使用 `--source` 与 `--debs` 参数，见[开发验证](deployment.md#开发验证)。
- 出现 `Missing ARM64 image` 时先准备镜像。GTSAM 链接失败时检查 GOS 上的头文件、动态库、Eigen 和 Boost 版本，避免混用 x86 与 ARM64 二进制。
- 任务运行中会阻止更新。先在原控制台结束录制或定位会话。更新中断后先检查机上进程和磁盘，不要重复启动构建。若日志提示回滚未完成，保留提示中的临时目录用于恢复。

## 录制与定位

在 **GOS 主机**查看录制状态和机载程序，以下命令不下发运动路线。`status` 可能启动空闲的导航容器。

```bash
cd /var/opt/robot/data/fyp_nav_ws
python3 m20-bievr/mapper/record.py status
sudo journalctl -u m20-bievr-record -n 60 --no-pager
sudo bash m20-mapping-nav/SCAN-Planner-Ros2/deploy/gos/m20_gos.sh status
tail -n 60 data/logs/step1_nav.log
```

| 现象 | 处理 |
| --- | --- |
| 实时预览停住 | 先重连，检查 `phase`、`ready`、点云和轨迹是否更新。网络中断只会影响查看，勿直接重复开录 |
| 录制结束却没有新图 | 核对 `free_gib` 和 `phase`。查看 `m20-bievr/web/任务编号/` 下的 `capture.log`、`mapping.log`。失败时保留原包 |
| 实机拒绝所选地图 | 检查 GOS 上是否有同名 PCD 和匹配的 `.localization.json`。核对 `m20-bievr/mapper/m20.yaml`。示例图不能直接用于实机定位 |
| 地图上看不到机身 | 先确认定位已启动，机器狗静止，雷达和 IMU 有数据。选择实际所在层，在「重定位」从当前位置向机头拖动。必要时交还底盘，在诊断区单独重启定位 |
| 巡检开始后暂停 | 查看顶部遥控器模式、接管开关和诊断里的步态、定位与障碍信息。清除真实障碍后等待机载复核。任务已中断时重新规划剩余路线并手动执行 |

### 用保留的原包重建

先确认没有录制、定位或巡检任务。对已结束、只有一个 SQLite 数据文件的包，在 **GOS 主机**执行以下命令。替换示例包目录名，使用未占用的输出名。

```bash
cd /var/opt/robot/data/fyp_nav_ws/m20-bievr
ls ../data/bags
sudo bash mapper/gos.sh replay YOUR_BAG_NAME recheck_01
cat results/recheck_01_map/summary.txt
```

此命令把结果写入 `results/`，用于对比。网页发布还要建立定位校验文件。不要直接用重建文件覆盖在用地图。
