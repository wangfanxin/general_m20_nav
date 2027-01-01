#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
data="${M20_DESKTOP_DATA:-${XDG_DATA_HOME:-$HOME/.local/share}/m20}"
mkdir -p "$data/maps" "$data/routes"
export M20_LAST_MAP="$data/.last-map"
export M20_DESKTOP_PLANNER=1 M20_DESKTOP_CAPTURE=1 PYTHONUNBUFFERED=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
config="${XDG_CONFIG_HOME:-$HOME/.config}/m20"
if [[ -f "$config/walking-envelope.json" ]]; then
  export M20_CLEARANCE_FILE="$config/walking-envelope.json"
fi
if [[ -f "$config/footprint.json" ]]; then
  export M20_FOOTPRINT_FILE="$config/footprint.json"
fi

# Seed an empty data directory only. Never replace an operator's current map.
shopt -s nullglob
maps=("$data/maps/"*.pcd)
if (( ! ${#maps[@]} )); then
  cp -n UI/example/stair_new2_204719.pcd "$data/maps/"
  maps=("$data/maps/"*.pcd)
fi
initial="${maps[0]}"
if [[ -f "$M20_LAST_MAP" ]]; then
  previous="$(<"$M20_LAST_MAP")"
  if [[ "$previous" == *.pcd && "$previous" != */* && -f "$data/maps/$previous" ]]; then
    initial="$data/maps/$previous"
  fi
fi
if [[ ${2:-} == --log ]]; then exec >>"$data/console.log" 2>&1; fi
exec python3 UI/server/map_route_editor.py --offline --host 127.0.0.1 --port "${1:-18088}" \
  --maps-dir "$data/maps" --routes-dir "$data/routes" --pcd "$initial" --body-height 0.50
