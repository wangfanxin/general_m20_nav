#!/usr/bin/env bash
# GOS command surface used over SSH by the M20 desktop console.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
REPO_PARENT="$(cd "${REPO_DIR}/.." && pwd)"
WS_HOST_DIR="${M20_WS_HOST_DIR:-${REPO_PARENT}}"
if [[ "${REPO_PARENT##*/}" == m20-mapping-nav && -d "${REPO_PARENT}/../m20-bievr" ]]; then
  WS_HOST_DIR="${M20_WS_HOST_DIR:-$(cd "${REPO_PARENT}/.." && pwd)}"
  : "${M20_CONTAINER_NAME:=m20_mapping_nav}"
  # The split policy assigns auxiliary processes to the little cores.
  : "${M20_CPUSET:=0-7}"
fi
DATA_HOST_DIR="${M20_DATA_HOST_DIR:-${WS_HOST_DIR}/data}"
if [[ -z "${M20_CLEARANCE_FILE:-}" ]] && [[ -f "$DATA_HOST_DIR/walking-envelope.json" || -f /ws/data/walking-envelope.json ]]; then
  export M20_CLEARANCE_FILE=/ws/data/walking-envelope.json
fi

GOS_HOST="${M20_GOS_HOST:-10.21.31.104}"
CONTAINER_NAME="${M20_CONTAINER_NAME:-scan_planner_m20pro}"
ROBOT_ENV=(-e "M20_GOS_DDS_IP=${M20_GOS_DDS_IP:-10.21.31.104}"
           -e "M20_AOS_HOST=${M20_AOS_HOST:-10.21.31.103}"
           -e "M20_BASIC_SERVER_PORT=${M20_BASIC_SERVER_PORT:-30001}"
           -e "M20_CLEARANCE_FILE=${M20_CLEARANCE_FILE:-}")
IMAGE_NAME="${M20_DOCKER_IMAGE:-m20-scan-planner:humble-arm64}"
CPUSET="${M20_CPUSET:-4-7}"
CPU_PROFILE="${M20_CPU_PROFILE:-split}"
case "${CPU_PROFILE}" in
  split|shared|off) ;;
  *) echo "[WARN] Invalid M20_CPU_PROFILE. Using shared." >&2; CPU_PROFILE=shared ;;
esac
DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
DEFAULT_BODY_HEIGHT="0.50"

IN_CONTAINER=false
CONTAINER_REPO_DIR="/ws/SCAN-Planner-Ros2"
if [[ -f "/.dockerenv" ]] || [[ "${REPO_DIR}" == "/ws/"* ]]; then
  IN_CONTAINER=true
  CONTAINER_REPO_DIR="${REPO_DIR}"
fi

DOCKER_CMD=()
detect_docker() {
  if [[ ${#DOCKER_CMD[@]} -gt 0 ]]; then
    return 0
  fi
  if docker info >/dev/null 2>&1; then
    DOCKER_CMD=(docker)
  elif sudo -n docker info >/dev/null 2>&1; then
    DOCKER_CMD=(sudo docker)
  else
    DOCKER_CMD=(sudo docker)
  fi
}


print_help() {
  echo 'm20_gos.sh up | build | status | logs [nav|imu] | cpu | check | check-chassis | check-plan | stop | down'
  echo 'Navigation starts in standby from the desktop after map verification.'
}

resolve_gos_pcd() {
  local raw="${1:-}"
  if [[ -z "${raw}" ]]; then
    echo "[ERROR] Specify a field map with --pcd." >&2
    return 2
  fi
  if [[ "${raw}" != *.pcd ]]; then
    raw="${raw}.pcd"
  fi
  if [[ "${raw}" != /* ]]; then
    raw="/ws/data/maps/${raw}"
  fi
  echo "${raw}"
}

ensure_container() {
  if [[ "${IN_CONTAINER}" == "true" ]]; then
    mkdir -p /ws/data/maps /ws/data/bags /ws/data/routes /ws/data/logs
    return 0
  fi

  detect_docker
  mkdir -p "${DATA_HOST_DIR}/maps" "${DATA_HOST_DIR}/bags" \
           "${DATA_HOST_DIR}/routes" "${DATA_HOST_DIR}/logs"

  local state
  state="$("${DOCKER_CMD[@]}" inspect -f '{{.State.Running}}' "${CONTAINER_NAME}" 2>/dev/null || echo "missing")"
  if [[ "${state}" == "true" ]]; then
    return 0
  elif [[ "${state}" == "false" ]]; then
    echo "[GOS] Starting existing persistent container '${CONTAINER_NAME}'..."
    "${DOCKER_CMD[@]}" start "${CONTAINER_NAME}" >/dev/null
    return 0
  fi

  if ! "${DOCKER_CMD[@]}" image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
    echo "[ERROR] Docker image '${IMAGE_NAME}' not found on GOS." >&2
    echo "        Load it first: sudo docker load < /path/to/m20-scan-planner-arm64.tar.gz" >&2
    exit 1
  fi

  echo "[GOS] Creating persistent detached container '${CONTAINER_NAME}' (cpuset=${CPUSET})..."
  local -a lio_mount=()
  if [[ -d "${WS_HOST_DIR}/m20-bievr" ]]; then
    lio_mount=(-v "${WS_HOST_DIR}/m20-bievr:/ws/m20-bievr:ro")
  fi
  # Source and persistent robot data are separate mounts.
  "${DOCKER_CMD[@]}" run -dit \
    --name "${CONTAINER_NAME}" \
    --restart unless-stopped \
    --cpuset-cpus="${CPUSET}" \
    --network host \
    --ipc host \
    -e "ROS_DOMAIN_ID=${DOMAIN_ID}" \
    "${ROBOT_ENV[@]}" \
    -e "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" \
    -e "CYCLONEDDS_URI=file://${CONTAINER_REPO_DIR}/deploy/docker/cyclonedds_m20.xml" \
    -v "${REPO_DIR}:${CONTAINER_REPO_DIR}" \
    -v "${DATA_HOST_DIR}:/ws/data" \
    "${lio_mount[@]}" \
    -w "${CONTAINER_REPO_DIR}" \
    "${IMAGE_NAME}" bash >/dev/null
  echo "[OK] Container '${CONTAINER_NAME}' is up (survives SSH/WiFi disconnects)."
}

run_in_container() {
  local cmd="$1"
  local full_cmd="set -eo pipefail
export M20_PCT_RUNTIME=/ws/SCAN-Planner-Ros2/build/m20_pct_runtime
export M20_CPU_PROFILE=${CPU_PROFILE}
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ -f ${CONTAINER_REPO_DIR}/deploy/docker/cyclonedds_m20.xml ]]; then
  export CYCLONEDDS_URI=file://${CONTAINER_REPO_DIR}/deploy/docker/cyclonedds_m20.xml
fi
source /opt/ros/humble/setup.bash
if [[ -f ${CONTAINER_REPO_DIR}/install/local_setup.bash ]]; then
  source ${CONTAINER_REPO_DIR}/install/local_setup.bash
fi
cd ${CONTAINER_REPO_DIR}
mkdir -p /ws/data/maps /ws/data/bags /ws/data/routes /ws/data/logs
${cmd}"

  if [[ "${IN_CONTAINER}" == "true" ]]; then
    bash -c "${full_cmd}"
  else
    ensure_container
    "${DOCKER_CMD[@]}" exec "${ROBOT_ENV[@]}" "${CONTAINER_NAME}" bash -c "${full_cmd}"
  fi
}

run_in_container_tty() {
  local cmd="$1"
  local full_cmd="set -eo pipefail
export M20_PCT_RUNTIME=/ws/SCAN-Planner-Ros2/build/m20_pct_runtime
export M20_CPU_PROFILE=${CPU_PROFILE}
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ -f ${CONTAINER_REPO_DIR}/deploy/docker/cyclonedds_m20.xml ]]; then
  export CYCLONEDDS_URI=file://${CONTAINER_REPO_DIR}/deploy/docker/cyclonedds_m20.xml
fi
source /opt/ros/humble/setup.bash
if [[ -f ${CONTAINER_REPO_DIR}/install/local_setup.bash ]]; then
  source ${CONTAINER_REPO_DIR}/install/local_setup.bash
fi
cd ${CONTAINER_REPO_DIR}
${cmd}"

  if [[ "${IN_CONTAINER}" == "true" ]]; then
    bash -c "${full_cmd}"
  else
    ensure_container
    "${DOCKER_CMD[@]}" exec -it "${ROBOT_ENV[@]}" "${CONTAINER_NAME}" bash -c "${full_cmd}"
  fi
}

ensure_imu_relay() {
  run_in_container '
if ps -eo comm=,args= | awk '\''$1 ~ /^python/ && $0 ~ /m20_imu_relay\.py/ {ok=1} END{exit !ok}'\''; then
  echo "[OK] IMU FastDDS relay (/IMU -> /m20/imu) already running."
else
  echo "[GOS] Starting background FastDDS IMU relay (/IMU -> /m20/imu)..."
  nohup env -u FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    python3 deploy/gos/m20_cpu.py python3 /ws/SCAN-Planner-Ros2/m20/runtime/m20_imu_relay.py \
      --input /IMU --output /m20/imu \
    </dev/null >/ws/data/logs/imu_relay.log 2>&1 &
  sleep 2
  if ps -eo comm=,args= | awk '\''$1 ~ /^python/ && $0 ~ /m20_imu_relay\.py/ {ok=1} END{exit !ok}'\''; then
    echo "[OK] IMU relay started (log: /ws/data/logs/imu_relay.log)."
  else
    echo "[ERROR] IMU relay failed to start; recent log:" >&2
    tail -n 20 /ws/data/logs/imu_relay.log >&2 || true
    exit 1
  fi
fi
'
}

stop_workloads() {
  run_in_container '
echo "[GOS] Sending graceful SIGINT to running mapping/reloc/navigation/bag processes..."
PIDS=$(ps -eo pid=,comm=,args= | awk '\''$2 != "bash" && $2 != "sh" && $2 != "awk" && $0 ~ /(twist_to_nav_cmd_bridge\.py|map_route_editor\.py|scan_planner_node|closed_loop_controller|reference_path_publisher\.py|base_link_cloud_filter_node|odom_to_tf\.py|bievr_localize|ros2 bag record|ros2 launch scan_planner)/ {print $1}'\'')
if [[ -n "${PIDS}" ]]; then
  echo "${PIDS}" | xargs -r kill -INT 2>/dev/null || true
fi

for _ in $(seq 1 30); do
  LEFT=$(ps -eo pid=,comm=,args= | awk '\''$2 != "bash" && $2 != "sh" && $2 != "awk" && $0 ~ /(bievr_localize|scan_planner_node|closed_loop_controller|base_link_cloud_filter_node|twist_to_nav_cmd_bridge\.py|map_route_editor\.py|ros2 bag record)/ {print $1}'\'')
  if [[ -z "${LEFT}" ]]; then
    echo "[OK] All workload processes stopped cleanly."
    exit 0
  fi
  sleep 1
done

echo "[WARN] Some processes did not exit after 30s; sending SIGTERM..."
echo "${LEFT}" | xargs -r kill -TERM 2>/dev/null || true
sleep 1
for pid in ${LEFT}; do
  if kill -0 "$pid" 2>/dev/null; then
    echo "[ERROR] Workload $pid still active. Keep the other planner stopped." >&2
    exit 1
  fi
done
echo "[OK] Stop sequence finished."
'
}

cmd_up() {
  ensure_container
  ensure_imu_relay
}


cmd_build() {
  if [[ "$IN_CONTAINER" == false ]]; then
    bash "$REPO_DIR/pct/preprocess/build_gos.sh"
  fi
  run_in_container 'bash deploy/gos/build.sh'
}

cmd_check() {
  local duration="${1:-5}"
  ensure_container
  ensure_imu_relay
  run_in_container "
python3 /ws/SCAN-Planner-Ros2/m20/runtime/m20_sensor_check.py \
  --lidar /LIDAR/POINTS --imu /m20/imu --duration ${duration} \
  2> >(grep -v 'ddsi_udp_conn_write' >&2)
"
}

cmd_check_chassis() {
  local duration="${1:-5}"
  ensure_container
  run_in_container "
env -u FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  python3 /ws/SCAN-Planner-Ros2/m20/runtime/m20_field_diag.py \
    --mode chassis --duration ${duration}
"
}

cmd_check_plan() {
  local duration="5"
  local req_flag=""
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --require-bspline) req_flag="--require-bspline"; shift ;;
      *)                 duration="$1"; shift ;;
    esac
  done
  ensure_container
  run_in_container "
python3 /ws/SCAN-Planner-Ros2/m20/runtime/m20_field_diag.py \
  --mode plan --duration ${duration} ${req_flag} \
  2> >(grep -v 'ddsi_udp_conn_write' >&2)
"
}

require_mapping_idle() {
  if [[ "$IN_CONTAINER" == false && -d "$WS_HOST_DIR/m20-bievr" ]] &&
     systemctl is-active --quiet m20-bievr-record; then
    echo "[ERROR] 录制或重建任务运行中，请先等待任务结束。" >&2
    return 1
  fi
}

check_navigation_mode() {
  python3 "$REPO_DIR/m20/runtime/m20_basic_client.py"
}


cmd_nav() {
  local pcd=""
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --pcd) pcd="$2"; shift 2 ;;
      --gait) [[ "$2" == basic ]] || return 2; shift 2 ;;
      --port) [[ "$2" == 8088 ]] || return 2; shift 2 ;;
      *) return 2 ;;
    esac
  done
  if [[ ! "$pcd" =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.-]*\.pcd$ ]]; then
    echo "An explicit field map (--pcd NAME.pcd) is required." >&2
    return 2
  fi
  if [[ "$IN_CONTAINER" == false ]]; then
    exec 8>"$WS_HOST_DIR/.m20-deploy.lock"
    flock -n 8 || { echo "Deployment or startup in progress" >&2; return 1; }
  fi
  require_mapping_idle
  pcd="$(resolve_gos_pcd "$pcd")"
  # Verify the installed ROS and solver payloads before changing any workload.
  run_in_container "
test -x install/scan_planner/lib/scan_planner/scan_planner_node
python3 /ws/m20-bievr/mapper/start_localizer.py --verify $pcd
cd /tmp
PYTHONPATH=/ws/SCAN-Planner-Ros2/install/scan_planner/lib/scan_planner python3 -c 'from pct.preprocess.pct_global import verify_onboard; verify_onboard()'
"
  ensure_imu_relay
  stop_workloads
  run_in_container "
export M20_CHASSIS_STANDBY=1
nohup ros2 launch scan_planner navigation.launch.py pcd_map_file:=$pcd \
  enable_imu_relay:=false bridge_dryrun:=false default_gait:=basic auto_set_gait:=true \
  stair_up_vx:=0.40 body_height:=0.50 editor_port:=8088 \
  \"launch-prefix:=python3 deploy/gos/m20_cpu.py\" \
  </dev/null >/ws/data/logs/step1_nav.log 2>&1 &
LAUNCH_PID=\$!
sleep 4
echo '--- Recent Step 1 log (filtered) ---'
grep -v 'ddsi_udp_conn_write' /ws/data/logs/step1_nav.log | tail -n 25 || true
echo '------------------------------------'
if ! kill -0 \"\$LAUNCH_PID\" 2>/dev/null || grep -Eq 'process has died|Caught exception in launch|executable .* not found' /ws/data/logs/step1_nav.log; then
  echo '[ERROR] Startup failed. Check step1_nav.log and stop remaining workloads.' >&2
  exit 1
fi
echo 'Step 1 launch started. Verify localization, bridge and check-plan before execution.'

"
}

cmd_status() {
  if [[ "${IN_CONTAINER}" != "true" ]]; then
    detect_docker
    echo "=== GOS Container ==="
    "${DOCKER_CMD[@]}" ps -a --filter "name=^/${CONTAINER_NAME}$" \
      --format "table {{.Names}}\t{{.Status}}\t{{.Image}}"
  fi
  ensure_container
  run_in_container '
echo "=== Active ROS 2 Processes ==="
PROCS=$(ps -eo pid=,comm=,args= | awk '\''$2 != "bash" && $2 != "sh" && $2 != "awk" && $0 ~ /(m20_imu_relay\.py|bievr_localize|scan_planner_node|closed_loop_controller|twist_to_nav_cmd_bridge\.py|map_route_editor\.py|base_link_cloud_filter_node|odom_to_tf\.py|reference_path_publisher\.py|ros2 bag record)/'\'')
if [[ -n "${PROCS}" ]]; then
  echo "${PROCS}"
else
  echo "(none)"
fi
echo "=== Saved Prior Maps (/ws/data/maps) ==="
ls -lh /ws/data/maps/*.pcd 2>/dev/null || echo "(none)"
echo "=== Saved Mode 3 Routes (/ws/data/routes) ==="
ls -lh /ws/data/routes/*.yaml 2>/dev/null || echo "(none)"
echo "=== Saved Rosbags (/ws/data/bags) ==="
ls -ld /ws/data/bags/* 2>/dev/null || echo "(none)"
echo "=== Logs (/ws/data/logs) ==="
ls -lh /ws/data/logs/*.log 2>/dev/null || echo "(none)"
'
}

cmd_logs() {
  local target="step1"
  local follow=false
  while [[ $# -gt 0 ]]; do
    case "$1" in
      -f|--follow) follow=true; shift ;;
      *)           target="$1"; shift ;;
    esac
  done
  local logfile="/ws/data/logs/step1_nav.log"
  case "${target}" in
    step1|nav)   logfile="/ws/data/logs/step1_nav.log" ;;
    imu)         logfile="/ws/data/logs/imu_relay.log" ;;
    *)
      echo "[ERROR] Unknown log target '${target}' (choose: nav, imu)" >&2
      exit 2
      ;;
  esac
  ensure_container
  if [[ "${follow}" == "true" ]]; then
    run_in_container_tty "
if [[ ! -f \"${logfile}\" ]]; then
  echo '(log file not created yet: ${logfile})'
  exit 0
fi
tail -n 40 -f \"${logfile}\" | grep --line-buffered -v 'ddsi_udp_conn_write'
"
  else
    run_in_container "
if [[ ! -f \"${logfile}\" ]]; then
  echo '(log file not created yet: ${logfile})'
  exit 0
fi
grep -v 'ddsi_udp_conn_write' \"${logfile}\" | tail -n 50
"
  fi
}

cmd_down() {
  local rm_container=false
  if [[ "${1:-}" == "--rm-container" ]]; then
    rm_container=true
  fi
  stop_workloads || true
  run_in_container 'ps -eo pid=,comm=,args= | awk '\''$2 ~ /^python/ && $0 ~ /m20_imu_relay\.py/ {print $1}'\'' | xargs -r kill -INT 2>/dev/null || true' || true
  if [[ "${rm_container}" == "true" && "${IN_CONTAINER}" != "true" ]]; then
    detect_docker
    "${DOCKER_CMD[@]}" rm -f "${CONTAINER_NAME}" 2>/dev/null || true
    echo "[OK] Removed container '${CONTAINER_NAME}' (persistent data in ${WS_HOST_DIR}/data preserved)."
  else
    echo "[OK] Stopped all nodes and IMU relay."
  fi
}

cmd_shell() {
  run_in_container_tty "exec bash"
}

SUBCMD="${1:-help}"
shift || true

case "${SUBCMD}" in
  up)           cmd_up "$@" ;;
  build)        cmd_build "$@" ;;
  check|check-chassis|check-plan)
    [[ $# == 0 || ( $# == 1 && "$1" =~ ^[0-9]{1,3}$ ) ]] || exit 2
    "cmd_${SUBCMD//-/_}" "$@" ;;
  pct-build)
    if [[ $# -lt 1 || $# -gt 2 || ( $# -eq 2 && "$2" != --check ) ]]; then
      echo "Usage: m20_gos.sh pct-build <map> [--check]" >&2
      exit 2
    fi
    pcd_arg="$(resolve_gos_pcd "$1")"
    run_in_container "exec nice -n 10 python3 pct/preprocess/build.py $(printf '%q' "$pcd_arg") ${2:-}"
    ;;
  nav-standby) cmd_nav "$@" ;;
  nav-diagnostics) run_in_container "python3 deploy/gos/m20_cpu.py --diagnostics" ;;
  nav-relocalize)
    [[ $# == 1 && "$1" =~ ^[a-f0-9]{24}$ ]] || exit 2
    run_in_container "python3 /ws/m20-bievr/mapper/start_localizer.py --restart $1" ;;
  nav-chassis)
    [[ $# == 2 && "$1" =~ ^[a-f0-9]{24}$ && "$2" =~ ^(claim|release)$ ]] || exit 2
    run_in_container "python3 m20/runtime/m20_basic_client.py --chassis $1 $2" ;;
  nav-check-mode) check_navigation_mode ;;
  stop)         stop_workloads ;;
  down)         cmd_down "$@" ;;
  cpu)          run_in_container 'python3 deploy/gos/m20_cpu.py --report' ;;
  status)       cmd_status ;;
  logs)         cmd_logs "$@" ;;
  shell)        cmd_shell ;;
  -h|--help|help) print_help ;;
  *)
    echo "[ERROR] Unknown command: ${SUBCMD}" >&2
    print_help
    exit 2
    ;;
esac
