<#
.SYNOPSIS
  一键从 Windows 将本仓库部署/同步到山猫 M20 Pro GOS (10.21.31.104)

.DESCRIPTION
  功能：
    1. 通过自带热点的定向路由或有线直连 GOS
    2. 打包同步 ros2_m20pro_deploy/ 源码与脚本至 GOS /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
    3. 自动修正 LF 换行、可执行权限、需要现有 Docker 权限；NOS 组播转发需单独检查
    4. 可选 -LoadImage <arm64镜像tar.gz> 首次离线导入 Docker 镜像
    5. 可选 -Build 编译 C++ 节点（改了 .cpp/.h 时加 -Build；仅改 .py/.yaml/.html 无需加）
    6. 自动重载机载网页控制中心 (:8090)，不中断机器狗当前底盘/充电状态

.EXAMPLE
  .\deploy_to_gos.cmd                                     # 增量同步脚本/配置/网页并重载 :8090
  .\deploy_to_gos.cmd -Build                              # 同步后增量编译 super_lio 与 scan_planner
  .\deploy_to_gos.cmd -FullBuild                          # 首次部署：全量编译全部 10 个 ROS 2 包
  .\deploy_to_gos.cmd -InstallService                     # 注册 GOS 开机自启 :8090 网页服务
#>
param(
  [string]$GosHost = $(if ($env:M20_GOS_HOST) { $env:M20_GOS_HOST } else { "10.21.31.104" }),
  [string]$User = $(if ($env:M20_SSH_USER) { $env:M20_SSH_USER } else { "user" }),
  [string]$LoadImage = "",
  [switch]$Build,
  [switch]$FullBuild,
  [switch]$InstallService
)

$ErrorActionPreference = "Stop"
$deployRoot = Split-Path -Parent $PSScriptRoot
. "$PSScriptRoot\m20_network.ps1"
$sshOpts = Initialize-M20Ssh
$scpOpts = $sshOpts
Write-Host "[1/4] GOS $GosHost (Wi-Fi / LAN)" -ForegroundColor Cyan
& ssh @sshOpts "$User@$GosHost" 'mkdir -p /var/opt/robot/data/fyp_nav_ws'
if ($LASTEXITCODE -ne 0) { throw "请先检查狗自带 Wi-Fi 与 m20.cmd network" }

# 1) 打包排除构建产物与临时文件
$tmpTar = Join-Path $env:TEMP "m20_deploy_sync.tar.gz"
if (Test-Path $tmpTar) { Remove-Item -Force $tmpTar }
Write-Host "[2/4] 打包本地源码 ($deployRoot)..." -ForegroundColor Cyan
Push-Location $deployRoot
try {
  & tar.exe --exclude="./build" --exclude="./install" --exclude="./log" --exclude="./data" --exclude="./.git" --exclude="__pycache__" -czf $tmpTar .
  if ($LASTEXITCODE -ne 0) { throw "tar 打包失败" }
} finally {
  Pop-Location
}

# 2) 上传压缩包（以及可选的离线 Docker 镜像）
Write-Host "[3/4] 上传至 GOS (/var/opt/robot/data/fyp_nav_ws)..." -ForegroundColor Cyan
& scp @scpOpts $tmpTar "$User@$GosHost`:/tmp/m20_deploy_sync.tar.gz"
if ($LASTEXITCODE -ne 0) { throw "scp 上传源码包失败" }
Remove-Item -Force $tmpTar -ErrorAction SilentlyContinue

$remoteImgArg = ""
if ($LoadImage) {
  if (-not (Test-Path $LoadImage)) { throw "找不到镜像文件: $LoadImage" }
  $imgName = Split-Path -Leaf $LoadImage
  if ($imgName -notmatch "^[a-zA-Z0-9_.-]+$") { throw "镜像文件名请使用英文、数字、点、下划线和短横线" }
  Write-Host "      正在上传离线 Docker 镜像 ($imgName)..." -ForegroundColor Yellow
  & scp @scpOpts $LoadImage "$User@$GosHost`:/var/opt/robot/data/fyp_nav_ws/$imgName"
  if ($LASTEXITCODE -ne 0) { throw "scp 上传 Docker 镜像失败" }
  $remoteImgArg = "/var/opt/robot/data/fyp_nav_ws/$imgName"
}

# 3) 在 GOS 解压、修权限、按需构建、重载 :8090 网页总控
Write-Host "[4/4] 在 GOS 完成同步与配置..." -ForegroundColor Cyan
$doBuild = if ($FullBuild) { "full" } elseif ($Build) { "fast" } else { "none" }
$doSvc = if ($InstallService) { "true" } else { "false" }

$remoteScript = @"
set -e
WS="/var/opt/robot/data/fyp_nav_ws"
REPO="`$WS/SCAN-Planner-Ros2"
CONTAINER=scan_planner_m20pro
if [ -d "`$WS/m20-bievr" ] && [ -f "`$WS/m20-mapping-nav/SCAN-Planner-Ros2/scripts/m20_gos.sh" ]; then
  REPO="`$WS/m20-mapping-nav/SCAN-Planner-Ros2"
  CONTAINER=m20_mapping_nav
fi
mkdir -p "`$REPO" "`$WS/data/maps" "`$WS/data/bags" "`$WS/data/routes" "`$WS/data/logs"

tar -xzf /tmp/m20_deploy_sync.tar.gz -C "`$REPO"
rm -f /tmp/m20_deploy_sync.tar.gz

# 清理 Windows CRLF 并恢复脚本可执行权限
find "`$REPO/scripts" "`$REPO/src/planner/plan_manage/scripts" "`$REPO/src/planner/plan_manage/config" "`$REPO/src/planner/plan_manage/launch" "`$REPO/src/planner/plan_manage/web" \
  -type f \( -name '*.sh' -o -name '*.py' -o -name '*.yaml' -o -name '*.html' \) -exec sed -i 's/\r$//' {} + 2>/dev/null || true
sed -i 's/\r$//' "`$REPO/deploy.sh" 2>/dev/null || true
chmod +x "`$REPO/deploy.sh" "`$REPO/scripts"/*.sh "`$REPO/scripts/m20_web_supervisor.py" "`$REPO/src/planner/plan_manage/scripts"/*.py 2>/dev/null || true

# 保持旧路径兼容软链接
if [ "`$CONTAINER" = scan_planner_m20pro ]; then
  ln -sf "`$REPO/scripts/m20_web_supervisor.py" "`$WS/m20_web_supervisor.py"
fi

docker info >/dev/null || { echo '[ERROR] GOS user needs Docker access.'; exit 1; }

# 可选：首次离线加载 Docker 镜像
if [ -n "$remoteImgArg" ] && [ -f "$remoteImgArg" ]; then
  echo "[GOS] Loading offline Docker image: $remoteImgArg ..."
  docker load --input "$remoteImgArg"
fi

# 确保容器在线
cd "`$REPO"
if docker image inspect m20-scan-planner:humble-arm64 >/dev/null 2>&1; then
  ./scripts/m20_gos.sh up
fi

# 可选：增量/全量编译
if [ "$doBuild" = "full" ]; then
  echo "[GOS] Running full ROS 2 build..."
  ./scripts/m20_gos.sh build
elif [ "$doBuild" = "fast" ]; then
  if [ -d "`$WS/m20-bievr" ]; then
    bash tools/pct_preprocess/build_gos.sh
  fi
  echo "[GOS] Running incremental build (super_lio + scan_planner)..."
  docker exec "`$CONTAINER" bash -lc 'source /opt/ros/humble/setup.bash && cd /ws/SCAN-Planner-Ros2 && MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --executor sequential --packages-select super_lio scan_planner --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DRMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
fi

# 可选：注册开机自启 :8090 控制中心服务
if [ "$doSvc" = "true" ]; then
  bash "`$REPO/scripts/install_gos_hub_service.sh"
else
  pkill -f '[m]20_web_supervisor\.py' || true
  sleep 1
  nohup python3 "`$REPO/scripts/m20_web_supervisor.py" </dev/null >"`$WS/data/logs/hub_8090.log" 2>&1 &
  sleep 1
fi

curl -fsS --retry 4 --retry-connrefused http://127.0.0.1:8090/api/hub/status | grep -q 'mapping-nav'
echo "[OK] GOS 部署完成，总控网页 :8090 在线！"
"@

$b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($remoteScript -replace "`r`n", "`n")))
& ssh @sshOpts "$User@$GosHost" "echo $b64 | base64 -d | bash"
if ($LASTEXITCODE -ne 0) { throw "GOS 端部署执行失败" }
Write-Host "[DONE] 一键部署成功！现在可双击桌面「山猫M20控制台」打开网页。" -ForegroundColor Green
