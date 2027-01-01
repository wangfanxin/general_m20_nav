# M20 自主导航控制台

用山猫 M20 Pro 的双雷达和 IMU 建图，在浏览器中选点、规划跨层路线并执行巡检。笔记本负责交互和离线仿真。实机的定位、全局规划、局部避障和底盘控制都在机器狗上运行。

[快速部署](#快速部署) · [架构与接口](doc/architecture.md) · [双端部署](doc/deployment.md) · [录图与巡检](doc/operation.md) · [故障排查](doc/troubleshooting.md)

## 快速部署

### 1　笔记本

准备 Windows、Git for Windows 和已初始化的 WSL 2 Ubuntu 22.04。首次安装需要联网，默认发行版名为 `Ubuntu`。在 PowerShell 中运行以下命令。

```powershell
git clone https://github.com/wangfanxin/general_m20_nav.git
Set-Location general_m20_nav
.\deploy\install.cmd
```

也可在资源管理器双击 [install.cmd](deploy/install.cmd)。安装器准备 WSL 依赖、编译 PCT，在桌面创建 **M20 网页控制台**。双击快捷方式打开 [本机控制台](http://127.0.0.1:18088/)。仅使用桌面仿真时，到这一步就可以试规划。

**第一次试跑**　空白数据目录会载入 [stair_new2_204719.pcd](UI/example/stair_new2_204719.pcd)。在「仿真模式」选 1F，点「设置起点」，在地图坐标约 `(1.0, -0.5)` 处落点，再点「选点」，在约 `(5.0, -0.6)` 处设置终点。点「规划路线」，查看结果后点「启动仿真」。这张实测图能识别三层，部分楼梯点云有断口。从上述起点到 2F 的 `(1.44, -3.06)` 未找到连续通行面。

### 2　机器狗

先检查 [GOS 环境与首次安装条件](doc/deployment.md#准备-gos)。GOS 需要 ARM64 Docker 镜像和本机 GTSAM 开发库。让机器狗停稳并结束现有定位、巡检和录图。笔记本连机器狗自带 Wi-Fi，保留网线用于下载依赖。在同一仓库运行以下命令，或双击 [update.cmd](deploy/update.cmd)。

```powershell
.\deploy\update.cmd
```

脚本将 BIEVR 和导航代码一起传到 GOS，在机载端编译、测试并安装。安装完成后由操作者启动定位。实机需要用这台机器录制并同步的地图。仓库示例仅供离线试用。

## 建图流程

```mermaid
flowchart TD
    A["笔记本 · 录制地图页"] -->|开始录制| B["NOS 暂停原厂规划"]
    B --> C["GOS 启动独立录制任务"]
    D["双雷达点云与 IMU"] --> C
    C --> E["BIEVR 时间同步、重力初始化、里程计"]
    C --> F["原始录包"]
    E -->|实时点云与轨迹| A
    E --> G["关键帧"]
    A -->|结束录制| H["GOS 回环与重力优化、点云清理"]
    G --> H
    H --> I["PCD、轨迹、定位校验文件"]
    I -->|按内容同步| J["笔记本地图列表"]
```

录制开始后先静止至少 3 秒。笔记本离线时，机载录制可继续。重连后再结束录制并同步结果。

## 巡检流程

```mermaid
flowchart TD
    A["笔记本 · 选择实机地图"] --> B["GOS · BIEVR 定位"]
    B -->|显示位姿，必要时拖动重定位| C["地图选点，点击规划路线"]
    C --> D["GOS · PCT 通行面与全局搜索"]
    D --> E["路线居中、分段优化、静态校验"]
    E -->|查看路线| F["遥控器切导航模式，接管底盘，点击开始巡检"]
    F --> G["GOS · SCAN 局部规划与避障"]
    B -->|实时位姿| G
    H["实时雷达"] --> G
    G --> I["B 样条轨迹与闭环跟踪"]
    I --> J["底盘桥接、自动步态、实时检查"]
    J --> K["M20 底盘"]
    L["遥控器切回常规模式"] -->|撤销接管并中断任务| J
```

**定位与底盘接管分开。** 实机页先看定位，再规划。开始执行后，笔记本断网或关闭网页都不会停车。停车检查点需要手动继续。要结束定位并交还原厂服务，使用「停止全部并恢复原厂」。

## 代码导航

| 目录 | 负责什么 | 从哪里读起 |
| --- | --- | --- |
| [doc](doc/) | 架构、部署、操作、排障 | [架构与接口](doc/architecture.md) |
| [slam](slam/) | BIEVR 建图、重力约束、回环和重定位 | [录制任务](slam/record.py) · [定位](slam/start_localizer.py) |
| [UI](UI/) | 地图编辑器、录制页、离线仿真 | [页面](UI/web/map_route_editor.html) · [服务端](UI/server/map_route_editor.py) |
| [pct](pct/) | 多层通行面、全局搜索和路线优化 | [通行面与搜索](pct/m20_pct.py) · [优化器](pct/preprocess/pct_global.py) |
| [scan_planner](scan_planner/) | 局部重规划、动态栅格、B 样条跟踪 | [状态机](scan_planner/plan_manage/src/scan_replan_fsm.cpp) |
| [m20](m20/) | 传感器、ROS 消息、底盘接口和运行参数 | [启动链路](m20/launch/navigation.launch.py) · [配置](m20/config/) |
| [deploy](deploy/) | 双端安装、更新、容器和资源分配 | [笔记本安装](deploy/install.cmd) · [机载更新](deploy/update.cmd) |

## 来源和许可

SCAN-Planner 移植部分见 [LICENSE](LICENSE) 和 [NOTICE](NOTICE)。PCT 的 [搜索实现](pct/search/NOTICE) 与 [上游代码](pct/preprocess/upstream/NOTICE) 保留各自许可。BIEVR 构建时按 [固定版本](slam/prepare_bundle.py) 获取源码和许可。分发时应同时查看各模块的许可证。
