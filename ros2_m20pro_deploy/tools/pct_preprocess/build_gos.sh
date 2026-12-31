#!/usr/bin/env bash
# Build with the host GTSAM ABI. Only the solver subprocess loads these libraries.
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p build
work=$(mktemp -d "$PWD/build/pct-gos.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
export XDG_CACHE_HOME="$work/cache"
if [[ $# == 0 ]]; then
  bash tools/pct_preprocess/build_planner.sh
  solver=$XDG_CACHE_HOME/m20-pct/navigation/planner-v1
elif [[ $# == 2 && $1 == --package ]]; then
  solver=$2
else
  echo 'usage: build_gos.sh [--package LOCAL_SOLVER]' >&2
  exit 2
fi
test "$("$solver" --version)" = 'PCT 35cd73f / GPMP / OSQP v1'
mkdir -p "$work/runtime/lib"
install -m755 "$solver" "$work/runtime/planner-v1"
ldd "$solver" > "$work/deps"
if grep 'not found' "$work/deps"; then exit 1; fi
while read -r name arrow path rest; do
  case "$name" in
    libgtsam.so*|libboost_*.so*|libmetis*.so*|libtbb*.so*)
      test "$arrow" = '=>'
      install -m644 "$path" "$work/runtime/lib/$name" ;;
  esac
done < "$work/deps"
LD_LIBRARY_PATH="$work/runtime/lib" "$work/runtime/planner-v1" --version
dest="$PWD/build/m20_pct_runtime"
if [[ -e "$dest" ]]; then mv "$dest" "$work/old"; fi
if ! mv "$work/runtime" "$dest"; then
  if [[ -d "$work/old" ]]; then mv "$work/old" "$dest"; fi
  exit 1
fi
echo "PCT runtime ready: $dest"
