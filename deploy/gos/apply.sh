#!/usr/bin/env bash
# Invoked via sudo by deploy/desktop/update.py. No route, mode change or ROS launch.
set -euo pipefail
[[ $EUID == 0 && $(uname -m) == aarch64 && $1 =~ ^[a-f0-9]{64}$ ]] || exit 2
cd "$(dirname "$0")"
printf '%s  release.tar.gz\n' "$1" | sha256sum -c -
ws=/var/opt/robot/data/fyp_nav_ws
nav="$ws/m20-mapping-nav/SCAN-Planner-Ros2"
lio="$ws/m20-bievr"
image=m20-scan-planner:humble-arm64
container=m20_mapping_nav
owner="${SUDO_USER:-user}"
id "$owner" >/dev/null
mkdir -p "$ws"
exec 8>"$ws/.m20-deploy.lock"
flock -n 8 || { echo 'Another deployment or navigation start is active.' >&2; exit 1; }
for dir in "$ws/data" "$ws/data/"{maps,bags,routes,logs} "$ws/m20-mapping-nav" "$lio" "$lio/web" "$lio/results"; do
  if [[ ! -d "$dir" ]]; then install -d -o "$owner" "$dir"; fi
done
stage=$(mktemp -d "$ws/.install.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
mkdir "$stage/lio"
tar --no-same-owner -xzf release.tar.gz -C "$stage"
tar --no-same-owner -xzf "$stage/mapper.tar.gz" -C "$stage/lio"
( cd "$stage/lio"; sha256sum -c mapper/deps.sha256 )
if [[ -e "$lio/mapper/m20.yaml" ]] && ! cmp -s "$lio/mapper/m20.yaml" "$stage/lio/mapper/m20.yaml"; then
  echo 'Keeping the robot calibration bound to the existing maps.'
  cp "$lio/mapper/m20.yaml" "$stage/lio/mapper/m20.yaml"
fi
idle() {
  if systemctl is-active --quiet m20-bievr-record; then
    echo 'Recording or rebuilding. Finish the task before updating.' >&2
    return 1
  fi
  PYTHONPATH="$stage/lio/mapper" python3 -c 'from record import require_idle; require_idle()'
}
idle
# Block new recording starts while switching the installed files.
exec 9>"$lio/web/lock"
flock -n 9 || { echo 'Map operation in progress.' >&2; exit 1; }
idle
if [[ -f image.tar.gz ]]; then docker load --input image.tar.gz; fi
[[ $(docker image inspect "$image" --format '{{.Architecture}}') == arm64 ]] ||
  { echo "Missing ARM64 image $image. See doc/deployment.md" >&2; exit 1; }
echo '[1/4] Compiling native PCT optimizer'
bash "$stage/nav/pct/preprocess/build_gos.sh"
echo '[2/4] Building BIEVR and checking the graph optimizer'
bash "$stage/lio/mapper/gos.sh" build
bash "$stage/lio/mapper/gos.sh" test
echo '[3/4] Building ROS 2 packages in an isolated container'
docker run --rm --network none --cpuset-cpus 4-7 \
  -v "$stage/nav:/ws/SCAN-Planner-Ros2" -w /ws/SCAN-Planner-Ros2 \
  "$image" bash -ec '
    bash deploy/gos/build.sh
    source install/setup.bash
    export M20_PCT_RUNTIME=$PWD/build/m20_pct_runtime
    export PYTHONPATH="$PWD/install/scan_planner/lib/scan_planner:${PYTHONPATH:-}"
    cd /tmp
    python3 -c "import map_route_editor, twist_to_nav_cmd_bridge; from pct.preprocess.pct_global import verify_onboard; verify_onboard()"
    ros2 launch scan_planner navigation.launch.py --show-args >/dev/null
  '
idle
echo '[4/4] Installing the verified builds'
# An existing idle container may have a bind mount on the previous source inode.
# Stop it only after validating the owner path. It starts on the next nav request.
if docker container inspect "$container" >/dev/null 2>&1; then
  mount=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/ws/SCAN-Planner-Ros2"}}{{.Source}}{{end}}{{end}}' "$container")
  [[ "$mount" == "$nav" ]] || { echo "Unexpected container mount $mount" >&2; exit 1; }
  if [[ $(docker inspect -f '{{.State.Running}}' "$container") == true ]]; then
    docker stop "$container" >/dev/null
  fi
fi
# The mapping catalog, recordings, maps and calibration stay outside the code swap.
# Do not replace unrecognized projects or silently remove an embedded data folder.
if [[ -e "$nav" ]]; then
  [[ -f "$nav/scripts/m20_gos.sh" || -f "$nav/deploy/gos/m20_gos.sh" ]] || exit 1
  if [[ -d "$nav/data" && -n $(find "$nav/data" -type f -print -quit) ]]; then
    echo "Move embedded data out of $nav/data before updating." >&2
    exit 1
  fi
fi
mkdir "$stage/old"
changes=()
rollback() {
  local i file
  for ((i=${#changes[@]}-1; i>=0; i--)); do
    file=${changes[i]}
    [[ ! -e "$file" ]] || mv -T "$file" "$stage/rejected-${file##*/}" || return 1
    [[ ! -e "$stage/old/${file##*/}" ]] || mv -T "$stage/old/${file##*/}" "$file" || return 1
  done
}
finish() {
  local status=$?
  trap - EXIT
  if (( status != 0 )); then
    rollback || { echo "Incomplete rollback. Retained $stage" >&2; exit 1; }
  fi
  rm -rf -- "$stage"
  exit "$status"
}
trap finish EXIT
swap() {
  local src=$1 dst=$2
  [[ ! -e "$dst" ]] || mv -T "$dst" "$stage/old/${dst##*/}"
  changes+=("$dst")
  mv -T "$src" "$dst"
}
for item in BIEVR-LIO mapper deps dep mapper_front mapper_graph mapper_live bievr_localize; do
  swap "$stage/lio/$item" "$lio/$item"
done
swap "$stage/nav" "$nav"
python3 "$lio/mapper/record.py" status | python3 -c 'import sys,json; s=json.load(sys.stdin); assert s["ok"] and s["available"]'
echo 'M20 update complete. Open the desktop console to start localization.'
