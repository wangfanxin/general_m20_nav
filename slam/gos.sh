#!/usr/bin/env bash
# GOS host entry. This mapper never joins a ROS network.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
image=m20-scan-planner:humble-arm64
mkdir -p "$root/results"
run=(docker run --rm --network none --cpuset-cpus 4-7 --pids-limit 128 --memory 7g
  --user "$(stat -c '%u:%g' "$root")" -e HOME=/tmp -e OPENBLAS_NUM_THREADS=1
  -e OMP_NUM_THREADS=1 -e ROS_LOCALHOST_ONLY=1 -e PYTHONDONTWRITEBYTECODE=1 -w /eval)
if [[ ${1:-} == build ]]; then
  exec "${run[@]}" --mount "type=bind,src=$root,dst=/eval" "$image" bash mapper/build.sh
fi
run+=(--mount "type=bind,src=$root,dst=/eval,readonly"
      --mount "type=bind,src=$root/results,dst=/eval/results")
case "${1:-}" in
  test) exec "${run[@]}" "$image" python3 mapper/test_graph.py /eval/mapper_graph ;;
  finish)
    [[ $# == 2 && $2 =~ ^[a-f0-9]{16}$ ]] || exit 2
    session="$root/web/$2/live"
    name="web_${2}_map"
    [[ -f "$root/web/$2/live.complete" && -f "$session/stats.txt" && ! -e "$root/results/$name" ]] || exit 2
    "${run[@]}" --mount "type=bind,src=$session,dst=/session,readonly" "$image" \
      taskset -c 6 ./mapper_graph /session "results/$name" --refine
    cat "$root/results/$name/summary.txt"
    ;;
  replay)
    bags=$(realpath "${M20_BAG_ROOT:-$root/../data/bags}")
    [[ $# -ge 2 && $# -le 4 ]] || { echo "replay BAG [NAME] [STRIDE]" >&2; exit 2; }
    bag=$2
    name=${3:-${bag}_$(date +%Y%m%d_%H%M%S)}
    stride=${4:-1}
    for part in "$bag" "$name"; do
      [[ $part =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.-]*$ ]] || { echo "invalid name";exit 2; }
    done
    [[ $stride =~ ^[1-8]$ ]] || exit 2
    dir=$(realpath "$bags/$bag")
    [[ $dir == "$bags/"* && -f "$dir/metadata.yaml" ]] || { echo "choose a finalized bag";exit 2; }
    shopt -s nullglob
    files=("$dir"/*.db3)
    [[ ${#files[@]} == 1 && ! -L ${files[0]} && ! -e ${files[0]}-wal ]] || {
      echo "requires one closed sqlite3 file, no pending WAL";exit 2; }
    [[ ! -e $root/results/$name && ! -e $root/results/${name}_map ]] || {
      echo "choose a fresh output name";exit 2; }
    "${run[@]}" --mount "type=bind,src=$dir,dst=/bag,readonly" "$image" bash -c '
      set -eo pipefail
      source /opt/ros/humble/setup.bash
      export LD_LIBRARY_PATH=/eval/dep/usr/lib/aarch64-linux-gnu:/eval/dep/usr/lib/aarch64-linux-gnu/atlas:${LD_LIBRARY_PATH:-}
      taskset -c 4-7 ./mapper_front "$1" "results/$2" "$3" 4
      taskset -c 6 ./mapper_graph "results/$2" "results/${2}_map" --refine
    ' -- "/bag/$(basename "${files[0]}")" "$name" "$stride"
    cat "$root/results/$name/stats.txt" "$root/results/${name}_map/summary.txt"
    echo "$root/results/${name}_map" ;;
  *) echo "gos.sh {build|test|finish TOKEN|replay BAG [OUTPUT_NAME] [STRIDE]}";exit 2 ;;
esac
