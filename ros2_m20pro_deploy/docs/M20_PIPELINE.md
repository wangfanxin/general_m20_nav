# M20 Pro 控制台数据流与迁移记录

## 起点与资料

本次阅读的远端默认分支为 `final_slam_nav`，提交 `68048a5`。另一个分支 `fire_terminal`（`81080fa`）是 Orin 端。两者分开部署，但默认分支本身也包含接收火警、改写巡检路径和控制速度的逻辑。以下先描述原始提交，再说明精简版。

[钉钉《山猫 M20 开发指南》](https://alidocs.dingtalk.com/i/p/OlnXRl7ed542DGLp/docs/mExel2BLV54bA9pbHvlrl10XWgk9rpMq) 已在本机找到。`D:\m20\_references\dingtalk_page.html` 中的 pubUrl 和 nodeId 均与链接一致，正文见同目录 `dingtalk_doc.txt`。这是本地快照，目标机固件版本和板卡配置尚需复核。

| 本地来源 | 本项目中的用途 |
|---|---|
| `dd_software_guide.txt` 第 1–3 节、`M20_ROS勘查记录_20260807.md` | 厂家 Wi-Fi 命名、板卡分工、既往热点网段与路由。热点网关来自既往实测，不能推定每台都相同。 |
| `dd_topic_cheatsheet.txt`、`dd_mode_mgmt.txt`、`dd_bs_proto.txt` | ROS 2 话题、使用模式、AOS 状态回读。 |
| `dd_nav_task.txt`、`dd_loc_module.txt` | 原厂导航的对照资料。原厂任务经 basic_server → /GOAL_GLOBAL 或 /GOAL_PLANNER → NOS 规划器，原厂地图由 drmap 管理。 |
| `M20_数据管线.md`、`M20_工作总览与清理记录.md` | 早期 Lightning-LM、Nav2 设想与后来的 NOS 定时建图记录。不可当作本仓库的运行配置。 |

本仓库执行自研 Mode 3 时不下发原厂 1003 导航任务，不依赖 MapID 切层，也不写原厂 active 地图。建图、定位和路径规划都在 GOS 完成，跨层共享同一个 world 三维坐标系。

## 原版管线（68048a5）

### 操作与进程

1. Windows 的 `windows/launch_m20_ui.ps1` 尝试直连 GOS，否则依次尝试现场 AOS 和 Orin 跳板。SSH 负责启动服务和必要时转发 8090、8088。启动、CLI 和部署三处的策略不一致。原脚本给特定现场写死了跳板地址。
2. GOS 主机上的 `scripts/m20_web_supervisor.py` 在 8090 提供总控。状态轮询汇总 Docker 进程、日志、地图、NOS 原厂规划服务、8088 编辑器和消防/充电任务。POST 请求进后台任务，HTTP 接收只表示受理，实际结果看任务日志。
3. `scripts/m20_gos.sh` 管理 GOS 上的 Humble 容器、IMU 转发器和互斥的建图/定位/导航进程。宿主机 `/var/opt/robot/data/fyp_nav_ws` 下的 `SCAN-Planner-Ros2` 和 `data` 分别挂载至容器 `/ws/SCAN-Planner-Ros2` 和 `/ws/data`，地图、路线、包和日志分别写入 `/ws/data/{maps,routes,bags,logs}`。Windows 部署包排除本地 data。控制台断网不保证机载任务停止。
4. AOS 负责运动控制和机身状态。NOS 原厂 planner.service 也能发 /NAV_CMD。原版总控建图时请求恢复原厂规划，启动实车导航前请求停止并检查原厂规划，全部停止时再请求恢复。直接运行 GOS CLI 没有总控代办的 NOS 操作。传感器接入前提是 NOS 的组播转发、GOS 的 rsdriver 和 IMU 可见，旧狗能通不能证明新狗已配置。

### 建图和重定位

```mermaid
flowchart LR
  A["AOS /IMU"] --> B["Fast DDS · m20_imu_relay.py"]
  B -->|/m20/imu| C["Step 0 · super_lio_node"]
  L["GOS rsdriver · /LIDAR/POINTS"] --> C
  B -->|/m20/imu| D["Step 1 · relocation_node"]
  L --> D
  C -->|map-stop| M[("maps/名称.pcd")]
  M --> D
  P["启动初值或 /initialpose"] --> D
  D -->|/lio/odom| O["world 中机身位姿"]
  M --> W["8088 编辑器与楼梯先验"]
  O --> W
  L --> F["base_link_cloud_filter_node"]
  F -->|/m20/lidar/points_filtered| G["局部 GridMap 和独立近障保护"]
```

- `/api/hub/mode1/start` → `map-start` → `step0_mapping.launch.py` → Super-LIO。原始前后合并点云和 IMU 进入滤波、去畸变和配准。静止初始化通过且日志出现 Map init done 后才开始采集行走轨迹。默认 lite 包只录 /m20/imu 和 /lio/odom，raw 再录 /LIDAR/POINTS，off 不录包。lite 无法回放原始激光重建地图。
- `/api/hub/mode1/stop` → `map-stop` → 正常结束建图进程，写 PCD 并检查文件。旧版开始同名采集前会删除已有 PCD 和楼梯区。多层应连续走完全程再停图，多个独立 PCD 不能直接按楼号拼接。
- `/api/hub/mode2/start` → `nav-dryrun` 或 `nav-live` → `deploy.sh --step step1` → `step1_navigation.launch.py`。重定位节点以 PCD、雷达、IMU 和位姿初值配准，输出 /lio/odom，TF 由 odom_to_tf.py 补发。原版自动读 dock_pose.json，找不到时仍给旧桩的 (8.50, −3.90, 0.20, 0, 0, 71.8°)。换场地有错层和错位风险。
- 同一原始云还有独立支路，经过机身裁剪、体素降采样和帧名规范化供规划与制动。定位不经过这条过滤支路。原版 Super-LIO 和规划前滤波器各有烟雾过滤，控制台能通过 /m20/smoke_filter_mode 切换。原版机身裁剪范围按消防负载放大，规划点云 Z 只保留 −0.30 到 +0.10 m，时间戳也被改写。

### 选点、执行和反馈

```mermaid
flowchart TD
  UI["8088 · map_route_editor.html"] -->|HTTP| ED["map_route_editor.py"]
  PCD[("PCD + 同名楼梯区 JSON")] --> ED
  ED -->|平层 A* 与楼梯体素 A*| R["有序地面航点 x,y,z"]
  R -->|保存或反向保存| Y[("routes/*.yaml")]
  R -->|发布前校验| I["/initial_path"]
  Y -->|显式 --route 时 reference_path_publisher| I
  I --> FSM["Mode 3 · scan_replan_fsm"]
  O["/lio/odom"] --> FSM
  G["滚动 GridMap"] --> FSM
  FSM -->|/planning/bspline| C["closed_loop_controller"]
  O --> C
  C -->|/cmd_vel| B["twist_to_nav_cmd_bridge.py"]
  O --> B
  ED -->|/m20/stairwell_zones 和 /m20/editor_estop| B
  B -->|dryrun| DR["/cmd_vel_dryrun"]
  B -->|live| A["AOS · /NAV_CMD 和 /GAIT"]
  A -->|/MOTION_INFO /MOTION_STATE /HES_STATUS| B
  B -->|/m20/execution_hold| C
  C -->|/planning/go2_execution_frozen| FSM
  FSM -->|/planning/route_status| ED
  B -->|/m20/bridge_status| ED
  G -->|/grid_map/occupancy| ED
```

1. 编辑器按 PCD 点的高度分布识别平层、层高和平台；人工修正的高程、楼梯框、上下入口和缓存路线与地图同名保存。平层用 2D 占据栅格、A* 和转角修形。跨层通过楼梯口接入 `stairwell_planner.py` 的 3D 体素 A*。网页可按楼层选点或单点规划，可导入、保存、反向保存 YAML。
2. 网页规划、保存、发布、底盘执行、实际到达是不同状态。在线按 /lio/odom 扣除机身高度取地面起点，/initial_path 传 world 系地面坐标，FSM 加一次 0.50 m 得到机身参考。规划器按近段有序投影推进，在实时局部体素中进行碰撞检测和 B 样条重规划。全局 PCD 不随实时障碍改写。
3. 控制器跟踪样条并将世界坐标误差转换为机身 vx、vy、偏航角速度。底盘桥独立检查数据新鲜度、位姿突变、急停、RL(17)、步态和扫掠空间。桥接暂停会反馈给控制器和 FSM。浏览器轮询编辑器查看位姿、占据、样条、桥接和任务状态，需看到与本任务对应的 REACHED 才表示到达。
4. 原版消防额外路径为 Orin → 编辑器 /api/fire/* → m20_fire_mission.py → 抢占巡检路线、靠近、对准、保持和返航。/m20/fire_hold 同时影响重定位和速度，/m20/fire_aim_active 让桥让权，/m20/reverse_return 改变控制器方向。m20_charge_mission.py 经 AOS basic_server 处理进退桩、模式切换和停靠，/m20/dock_align_cmd、/m20/charge_yield、/m20/manual_override 影响输出。仅不运行 Orin 仍会保留这些分支。

## 精简版（m20-mapping-nav）

### 哪些环节改变了

| 环节 | 原状与问题 | 本分支做法 |
|---|---|---|
| 接入 | Windows 有特定现场的跳板地址和 V0 启动器 | 经本机路由直达 GOS，去掉 V0 和 Orin 依赖。区分电脑到 GOS 的网络与机载 DDS 的网卡。 |
| 总控 | 有消防、回桩和任务抢占，接收旧场地默认初值 | 8090 只提供建图、规划、体检和停止恢复。默认空跑，实车必须显式确认。地图必选，位姿留空按建图原点。启动后检查 8088 版本、地图与底盘桥实际 dryrun 状态。 |
| 建图 | 同名覆盖，旧地图默认位于工作目录 | 拒绝同名 PCD 或楼梯标定，保留上次未合并的碎片。历史资料移到 `data/examples/`，不随代码同步到机上。 |
| 感知 | 消防设备外廓、烟雾、瞄准冻结、隧道特调 | 去掉相关订阅、滤波开关和保持逻辑。保留原始时间戳，规划云机身 Z 裁剪恢复 ±1.60 m，按原裸机外廓自滤。现场若有新载荷，重新复核外廓和离地高。 |
| 多楼层 | 旧版仍留部分楼梯算法，但 `HIDE_STAIRWELL_UI` 隐藏标定，`FLAT_ONLY_MODE` 压缩楼层，`fsm.flat_follow_odom_z` 将航点 Z 改为当前里程计 Z，`zone_adaptive_mode` 又关闭了步态切换 | [PCT](PCT.md) 从整张 PCD 提取带高程的可通行格，按 XYZ 搜索。楼层名称仅供查看和标记，桥接按实际路线和地形自动选择步态。 |
| 执行 | 消防逻辑可改变路线、速度及控制权 | 删除消防与自动充电任务、直控转向和返航抢占。保留独立 AOS 状态监测、遥控优先、硬软急停和新路线解锁。 |
| 换轨 | 只沿速度切向判断跟踪滞后，回转时侧偏可能超过 FSM 0.18 m 重新锚定门限 | 用平面误差控制时间轴，超过 0.14 m 暂停，保留 1.5 s 超时释放。制动保护独立生效。 |

### 从一楼终点选到三楼的具体过程

1. 同一次建图获得完整三维 PCD。网页加载地图后，从 [PCT 通行地面](PCT.md) 选择起终点、普通途经点或停车检查点。无需标定楼层、平台和楼梯入口。
2. PCT 在同一张多表面图上进行三维 A* 搜索。近邻格必须满足支撑、高差和净空条件。不同连通区域之间不生成跨越断口的路线。
3. GPMP 和 OSQP 分段平滑后，对平地用两侧点云做居中优化。保留起终点、停车点、楼梯和受保护路段。普通途经点最大偏移 60 cm，保留访问次序，按优化后的 XY 保存。编辑器保留世界系地面 Z，检查地面支撑和机身通道。在线执行前核对定位、当前位姿到首点的连接、急停及桥接独立计算的步态区间摘要。保存 YAML 不驱动底盘。
4. `/initial_path` → 有序三维参考 → FSM 局部规划（前瞻 2.4 m，坡段参考速度 0.22 m/s，终点容差 0.12 m）→ 样条跟踪 → 限速与制动。SCAN 栅格对新命中保护 1 s，衰减参数 4 s，机身附近 1.4 m 内需要空闲观测才能清除。Z 偏离参考走廊最多 0.35 m。名义参考速度与最终底盘限速分开设置。
5. 平地默认 `0x1001`，前进上限 0.55 m/s。按路径水平 10 m 内超过 0.50 m 的升降及 PCT 地面格中的台阶和明显颠簸识别步态区间。靠近区间时停稳后切至 `0x3003` 并等待确认，离开后恢复平地步态。下楼、转弯、平台与对正阶段前进上限 0.15 m/s。Step 1 默认申请直梯上行 0.40 m/s，只有地图踏面、实时雷达、姿态、沿梯方向和剩余制动距离满足条件才提速。机身里程计与地面高程默认相差 0.50 m。
6. 空跑发布 `/cmd_vel_dryrun`，不接管 NOS。实机由操作者选择导航模式。总控在暂停 NOS 前只读检查 AOS 1002/6 基础状态。桥接同时要求 `ControlUsageMode=1` 和 `/MOTION_INFO` 反馈 RL(17)。AOS 按 2 Hz 上报，超出 1.1 s 无有效状态、TCP 断开、退出导航或充电非空闲都会撤销当前控制权限。遥控器切到常规或辅助模式后，收到反馈即停止下发速度和步态，使用 `/m20/cancel_through` 取消 SCAN 中截至该时间戳的旧任务。模式未知且上次为导航时仅允许制动零速。恢复导航模式会生成新的会话，旧的页面请求、路径和样条不能解锁。重新发起执行时，路径和步态必须通过当前会话的校验，再等待新样条和速度指令。程序不自动切换使用模式。
7. 桌面实机入口使用 `nav-standby`，启动 BIEVR、SCAN 和未接管的桥接。遥控器模式只读。桌面通过 SSH 调用 GOS 上的 `nav-chassis`，桥接在自己的控制周期内接收本机 Unix 套接字请求。每次接管都更新会话，旧路线无效。只定位期间不发送速度或步态。原厂规划开关只操作 NOS 的 `planner.service`，切换时保留 BIEVR。桌面网页只提供仿真和实机两种入口。
8. 急停或异常时以实体急停和现场人员为准。关闭网页、断 Wi-Fi 不会撤销 GOS 任务。总控停止时先等待 GOS 停止，再启动 NOS 原厂规划，停机失败时禁止并行拉起另一套规划器。

### 三维预览和执行链的边界

1F、2F、3F 和三维建筑模型复用 `/api/floor_preview?floor=floor_1` 等接口。实现见 [m20_floor_preview.py](../src/planner/plan_manage/scripts/m20_floor_preview.py)，仅依赖 NumPy。流程如下。

1. 取本层地面以下 0.16 m 到上方 2.25 m 的有限点，遇到下一层时提前 0.25 m 截止。根据两个正交方向的投影集中度估计主墙方向，按局部坐标建立约 10 cm 的栅格，大图自适应降低分辨率。
2. 从密集地面向有实测支撑的稀疏边缘扩展，沿边界追踪外环和孔洞，再用 Douglas–Peucker 简化。将高于地面 0.25 m 的点分六段投票。在地面轮廓附近约 1.35 m 内找墙，沿细长的多高度回波再追踪约 2 m，保留梯井周边，排除核心区。拟合仅合并短缺口，门洞和拐角仍须看原始切片确认。中低回波单独成层。
3. 把轮廓变回地图世界坐标。Canvas 平面图按奇偶规则填充地面，三维模型对同一轮廓分条三角化并拉伸低墙。楼梯使用标定路径示意，单层投影到楼面，整栋和独立梯段保留高差。若轮廓不足，切回抽稀点云或体素。本层未覆盖区、斜墙、薄墙、小障碍及扫描重影都可能导致漏画、错画或不连续，规划与碰撞检查不使用这些轮廓。

开源实现对照

| 项目 | 参考的处理方法 |
|---|---|
| [RTAB-Map](https://github.com/introlab/rtabmap/blob/master/corelib/include/rtabmap/core/Parameters.h) | 区分地面与障碍，结合高度、聚类、半径和邻居数过滤。 |
| [floorplan-reconstruction-pipeline](https://github.com/srivabhi22/floorplan-reconstruction-pipeline) | 按相对高度截取墙面，投影到俯视占据栅格。 |
| [Cloud2BIM](https://github.com/VaclavNezerka/Cloud2BIM) | 从点密度和图像处理结果提取建筑构件。 |
| [RoomFormer](https://github.com/ywyue/RoomFormer) | 将俯视密度图转换为多边形平面布局。这里用几何规则提取轮廓，无需在 GOS 安装模型权重。 |
| [pcd2pgm_ui](https://github.com/alitekes1/pcd2pgm_ui) | 在预览中保留裁剪、降噪和点云对照。 |
| [PolyFit](https://github.com/LiangliangNan/PolyFit) 和 [Massing Studio](https://github.com/arch85-km/massing-studio) | 对照多边形表面重建与二维平面拉伸两种三维表达。此处使用平面拉伸。 |

加载 PCD 后，`/api/pointcloud_3d?solid=1` 从有限 XYZ 坐标生成体素中心索引。整图从 14 cm 起按数据量增大格长，最多 6 万格。楼梯区附带 `zone` 参数，裁出该区后从 10 cm 起独立计算。网页按楼层地面高度剖切，默认显示至离地 0.5 m，仅影响预览。整栋视图还保留标定楼梯间。单独查看已标定梯段时，去顶与去杂点同时开启会突出标定路径附近的实测点。浏览器只绘制体素的外表面，叠加当前路线和机身轨迹。地面、墙体与楼梯配色根据高程、邻接与标定范围估计。

去杂点可能隐藏孤立障碍，复核时关闭过滤并切换点云对照。预览缓存与平层栅格、楼梯三维 A*、通道检查和实时避障互相独立。离线网页仿真按路径坡度和朝向演示速度变化，真实加速条件由机载桥接判断。

GOS 收到整条路线后，定位、局部规划、控制器、桥接和 AOS 反馈形成机内闭环。浏览器只轮询遥测。失联时不能确认软件急停，恢复连接先检查任务状态，避免重复发车。桥接由单调时钟驱动，系统时钟相对单调时钟前跳或回拨超过 250 ms 时锁止，状态为 `clock_step_restart`。确认静止与同步稳定后，重启定位和规划并复核起点。重新发布旧路线不能清除时钟故障。

### 代码索引

| 位置 | 调试入口 |
|---|---|
| `windows/m20_network.ps1`、`scripts/m20_pc.sh` | Windows 临时路由、WSL 离线编辑和同步 |
| `scripts/m20_web_supervisor.py`、`scripts/m20_gos.sh`、`deploy.sh` | HTTP 受理、状态、进程编排与 launch 参数 |
| `src/localization/super_lio/` | 建图、重定位、初始位姿、点云和 IMU 处理 |
| `src/planner/plan_manage/launch/` 及同级 `config/` | Step 0/1、传感器、规划器和底盘桥的生效参数 |
| 同包 `web/map_route_editor.html`、`scripts/map_route_editor.py`、`scripts/m20_pct.py` 和 `pct/` | 点选、PCT 搜索、断口复核、步态区间和路线读写 |
| 同包 `src/scan_replan_fsm.cpp`、`src/closed_loop_controller.cpp` | B 样条、进度、重规划、跟踪与暂停 |
| 同包 `scripts/twist_to_nav_cmd_bridge.py`、`m20_basic_client.py`、`m20_collision_guard.py` | 限速、步态、使用模式、近障、急停和反馈 |

## 本机验证记录

在 WSL Ubuntu 22.04、ROS 2 Humble 中单独编译 10 个实机核心包。构建目录为 `~/m20-nav-check`，使用本机回环、独立 ROS 域和模拟传感器。Python 单测与 colcon 的统计口径不同，部分用例重复，不合并计数。

| 检查 | 结果 |
|---|---|
| Python 与 ROS 包测试 | Python 96 通过。colcon test-result 报告 100，零失败、零错误。 |
| 真实网页接口 → ROS 2 Step 1 → Mode 3 → 空跑 | 模拟静态里程计和点云，获得局部样条、空跑速度和急停反馈。未向实车发布。 |
| Windows 双网 | 模拟缺少热点、只有热点、只读、双网、重复执行和冲突。尚未用目标机热点实际改路由。 |
| 旧三层 PCD | 浏览器能切 1F、2F、3F，高程约 −0.492、4.529、9.140 m。2F→1F 样例生成 17 个点、约 12.96 m，首段因通道内点云被否决，不能用于发车。 |

仿真使用两段各水平长 3 m 的折返楼梯，踏步高 0.15 m，梯宽 1.4 m，平台深 1.6 m，累计爬升 3 m，模拟机身俯仰 23°。使用实际编辑器、局部规划器、闭环控制器和空跑桥，模拟运动学及传感器。第一次上下楼均到达，但重规划接点偏差约 18 cm，未通过原有 6 cm 门限。调整平面跟踪配速后，未修改测试门限，得到下表单次结果。

| 场景 | 结果 | 终点三维误差 | 最大换轨位置差 |
|---|---|---:|---:|
| 踏步上行 | REACHED | 1.2 cm | 4.6 mm |
| 踏步下行 | REACHED | 5.8 cm | 4.6 mm |
| 四点接触高度模型上行 | REACHED | 5.3 cm | 4.5 mm |
| 四点接触高度模型下行 | REACHED | 6.4 cm | 4.7 mm |
| 上行中实时点云突然出现箱体 | STALLED，未越障，机身模型最小间距 13.3 cm | 不适用 | 8.0 mm |

复现时先在完成编译的工程根目录执行下列命令。命令之间串行运行。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=81 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
T=src/planner/plan_manage/test
./scripts/m20_pc.sh test
python3 "$T/smoke_m20_web.py"
for options in '' '--down' '--contacts' '--contacts --down' '--obstacle box --late'
do
  python3 "$T/sim_m20_landing.py" 1.6 --steps --pitch 23 --check $options || break
done
```

### 直线上楼 0.40 m/s 回归

在上面命令中加入 `--up-vx 0.40`。以下为一轮 WSL 隔离仿真结果，传感器输入和执行机构均为模拟。速度指桥接输出。

| 场景 | 两跑峰值 | 平台中段峰值 | 结果 |
|---|---|---|---|
| 上楼 | 均为 0.40 m/s | 0.15 m/s | 56.58 s 到达，终点误差 5.7 cm |
| 四点接触上楼 | 均为 0.40 m/s | 0.15 m/s | 56.05 s 到达，终点误差 3.2 cm |
| 下楼 | 均为 0.15 m/s | 0.15 m/s | 74.62 s 到达，终点误差 3.8 cm |
| 中途出现箱体 | — | — | STALLED，未越障，机身模型到箱体最近约 23.3 cm |

上述测试不能确认刹车距离、负载重心、足端抓地和真实楼梯通过能力。按[现场指南](M20_FIELD_DEPLOY.md)从只读检查开始。


### 实机双雷达与步态切换

- BIEVR 定位直接读取 /LIDAR/POINTS。导航滤波器在裁剪和体素降采样之前，按 ring 分出两颗雷达，用每个点的 timestamp 组合 100 ms 窗口，边界在硬件整周期前 2 ms。两个分支共用机载 mapper/m20.yaml 的时差与两颗雷达的残余倾角。输出帧的时间取该窗最后一个校正过的采样时刻。
- 两头都越过窗口末端才能发帧。跳过启动首窗，丢弃单头、采样不完整、错误格式和过期的窗。SCAN 和实时保护消费同一份 /m20/lidar/points_filtered。点云超时仍为 350 ms。
- 进入导航模式后，平地默认 basic（0x1001），梯段使用 0x3003。首次起步和每次切换均检查 RL(17)、实际步态、静止反馈、机身高度和里程计。目标步态下连续稳定至少 0.6 秒后清掉旧指令，等待新速度。6 秒未稳定会锁止。高度由底盘反馈，规划参考 0.50 m 不会设置机身高度。
- 网页显示正在切步态、等待稳定、临时障碍或锁止原因。普通障碍解除后可以继续。锁止、遥控器接管或急停须排除原因后重新核对路线并由操作者执行。

### 机载规划耗时和停车回波

实机页的 `/api/plan_pct` 在 GOS 上完成，返回的 `planning_ms` 从取用 PCT 开始计到最终校验结束，不含网络耗时。点云按 0.5 m 分块索引，通行面仍按 0.12 m 栅格、沿路每 0.10 m 或更密检查，要求全程有共同连通分量。八核 split 配置在底盘空闲、无在途巡检时，允许规划请求线程临时使用局部规划核。正常结束和异常退出都恢复原来的 CPU 掩码。执行中不借用大核，定位和控制核配置不变。

实时保护触发时，`bridge_status.obstacle_hit` 和桥接日志记录一个命中点。XYZ 单位为米，以当前机身中心为原点，前、左、上为正，`age_s` 是采集至本次检查的秒数。`latest` 指该点来自最近一帧，历史点也可能是真实障碍。来源包括指令速度包络、反馈速度包络和楼梯前方间距检查。网页显示命中点的相对方位和时间，盲区按照 4 秒记忆窗口检查。

### 平地纠偏、局部重规划与单点复核

- 平地步态下，前向目标速度绝对值达到 0.15 m/s 后，横向速度从 0.05 m/s、转向从 0.04 rad/s 开始按比例输出。保留限幅、变化率限制和实时扫掠检查。原地转向、未知步态和楼梯继续使用起步死区。实机以反馈步态为准，仿真以配置的默认步态为准。
- SCAN 对当前可用样条最多提前 3.2 s 检查冲突，紧急制动窗口保持 1 s。直路有遮挡时比较左右候选的最小净距和横移量，整条候选曲线仍须通过碰撞校验。旧样条用尽时从实测位姿重建。近乎原路折返时先减速，让前圆柱靠近折返点，再对准返程。停车检查点和终点仍按原到达条件执行。
- 实时保护单点即停。只对时间同步的平地双雷达数据提前复核。触发点在历史 10 cm 邻域内必须孤立，同一侧雷达至少 3 个独立窗口的射线需要从距原点位 2.5 cm 内穿过，再延伸至少 10 cm。只采用量程小于 5.2 m 的实测端点，排除压到 5.3 m 的远射线。最早在采集 0.8 s 后移除这一条历史命中。新的命中仍立即生效。重复、遮挡、楼梯和缺少匹配位姿等情形保留 4 s 窗口。参数 isolated_hold_sec 设为 0 可关闭提前清除。
- 如果位姿消息晚于控制周期到达，先按现有信息停车。下一帧点云到达前，允许补配最新平地帧的 50 ms 内位姿。补配不刷新采集时间。字段 bridge_status.isolated_cleared 累计记录提前清除的历史点数。

桌面 ROS 2 环境下用 plan_manage/test/sim_m20_tracking.py 回归连续弯道，加 --retrace 测原路折返。用 sim_m20_blocked.py 的 pole、early、wall、low、outage、cleared 场景检查绕柱、提前重规划、受阻和恢复。仿真点云只有 XYZ，无法为提前清除提供雷达编号，因此 cleared 场景仍会保留完整保护窗口。带雷达编号的复核逻辑见 test_m20_pipeline_unit.py。
