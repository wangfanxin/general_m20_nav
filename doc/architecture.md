# 架构与接口

[返回首页](../README.md) · [部署](deployment.md) · [操作](operation.md) · [排障](troubleshooting.md)

## 进程和数据归属

| 运行位置 | 入口 | 负责的状态 |
| --- | --- | --- |
| Windows | [桌面启动器](../deploy/windows/open_local_console.ps1) | 快捷方式、浏览器、Windows 凭据 |
| WSL | [离线服务](../deploy/desktop/console.sh) | 本地地图、离线 PCT 规划、网页仿真、SSH 连接 |
| GOS 主机 | [录制任务](../slam/record.py) | 录制状态、原始包、建图结果、地图目录 |
| GOS 容器 | [导航启动文件](../m20/launch/navigation.launch.py) | 定位、规划、任务进度、轨迹跟踪、底盘接管 |
| NOS | `planner.service` | 原厂规划服务的启停 |
| AOS | [模式读取](../m20/runtime/m20_basic_client.py) | 遥控器使用模式、运动与步态反馈 |

笔记本始终从 `127.0.0.1:18088` 进入。录图页与规划页共用一个网页服务。实机模式通过 SSH 转发访问 GOS 的 8088 端口，实机选点和规划请求在机载编辑器中处理。部署时保留 ROS 包名 `scan_planner`，由 [CMake](../scan_planner/plan_manage/CMakeLists.txt) 装配来自 UI、PCT 和 M20 的脚本与配置。

## 从回波到地图

1. [capture.py](../slam/capture.py) 读取合并后的 `/LIDAR/POINTS`。原厂驱动已把两颗雷达的点变换到机身坐标。独立的 Fast DDS 子进程订阅 `/IMU`，通过进程管道交给采集端，录包内保存为 `/m20/imu`。
2. [front.cpp](../slam/front.cpp) 处理逐点时间、双雷达残余倾角和 IMU 时间偏置。[m20.yaml](../slam/m20.yaml) 分开设置位姿估计量程 30 m 与关键帧输出量程 10 m。默认时间修正和残余倾角为零，更换机器需要独立核验。
3. 静置窗口估计重力。运动时按 [重力约束](../slam/gravity.hpp) 处理有效观测。录制中可预览关键帧和位姿，最终地图使用优化后的位姿。
4. [graph.cpp](../slam/graph.cpp) 检验回环候选并优化轨迹。[map_refine.hpp](../slam/map_refine.hpp) 根据观测证据清理动态残影。仅被扫到一次的区域可能仍然缺点。
5. 发布 `.pcd`、`.bievr.json` 和 `.localization.json`。定位时 [start_localizer.py](../slam/start_localizer.py) 核验地图内容和建图配置的 SHA-256。只复制 PCD 可以做离线分析，实机还需要匹配的校验文件。

## 从点选到执行

| 阶段 | 输入与输出 | 对应实现 |
| --- | --- | --- |
| 地图选点 | XYZ 点云生成可选通行面，楼层标签只用于视图和拾取 | [编辑器](../UI/server/map_route_editor.py) |
| 全局搜索 | 多层支撑、净空与连通分量生成 12 cm 栅格，A* 选择通道 | [M20 搜索](../pct/search/worker.cpp) |
| 优化 | 上游 Building 切片按 10 cm 生成并缓存，结合通道居中、分段 GPMP 与 OSQP 处理候选路线。只有通过复核的候选才能替换原路线 | [预处理](../pct/preprocess/build.py) · [优化](../pct/preprocess/pct_global.py) |
| 任务执行 | 机载保存路线、检查点和两档速度，执行时分段发布 `/initial_path` | [巡检状态](../m20/runtime/m20_patrol.py) |
| 局部规划 | `/lio/odom`、`/m20/lidar/points_filtered` 和参考路径进入 SCAN，输出 `/planning/bspline` | [点云过滤](../m20/sensors/base_link_cloud_filter_node.cpp) · [局部规划](../scan_planner/plan_manage/src/scan_replan_fsm.cpp) |
| 指令 | 闭环跟踪产生 `/cmd_vel`，桥接器核对接管、步态和实时障碍后发布 `/GAIT` 与 `/NAV_CMD` | [跟踪](../scan_planner/plan_manage/src/closed_loop_controller.cpp) · [桥接](../m20/runtime/twist_to_nav_cmd_bridge.py) |

网页显示的体素尺寸、全局搜索网格、上游 PCT 切片和机载局部栅格分别服务于显示、路径搜索、优化与实时避障。调整视图不会修改通行性。楼梯接驳取决于真实支撑面连通。地图 Z 为地面参考高程，加 0.50 m 得到机身参考轨迹。该值不发送机身升降指令。

## 参数与运行边界

- [planner_m20.yaml](../m20/config/planner_m20.yaml) 叠加到基础规划参数上。[navigation.launch.py](../m20/launch/navigation.launch.py) 加载同一台机器的外廓并启动闭环跟踪。单独的 [实时检查](../m20/runtime/m20_collision_guard.py) 会处理动态回波。
- 机器专用的 `footprint.json` 和 `walking-envelope.json` 由两端各自保管。规划半宽、实时检查半宽从中心线量起。未提供外廓配置时使用 0.25 m 和 0.33 m。未标定动态净空时使用 0.80 m。详情见 [双端配置](deployment.md#机器专用参数)。
- GOS 的 [CPU 分配](../deploy/gos/m20_cpu.py) 按可用核心分组。定位、局部规划、控制和辅助进程分别运行。PCT 的原生优化器使用独立进程和匹配的运行库。
- 仅定位时可以拖动重定位。接管与恢复原厂由操作者选择。遥控器接管、急停、任务中断或服务重启后，需要重新确认位置和任务。断开网页没有撤销任务的作用。
