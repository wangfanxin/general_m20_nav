#!/usr/bin/env bash
# Ubuntu 22.04 on WSL. No ROS or robot connection is required.
set -euo pipefail
cd "$(dirname "$0")/../.."
if ! (python3 -c 'import numpy, yaml' && command -v g++ cmake git ssh flock >/dev/null &&
      test -f /usr/include/eigen3/Eigen/Core && test -f /usr/include/boost/serialization/serialization.hpp &&
      ldconfig -p | grep -F 'libboost_serialization.so ' >/dev/null); then
  sudo apt-get update
  sudo apt-get install -y build-essential cmake git openssh-client ca-certificates \
    python3 python3-numpy python3-yaml libeigen3-dev libboost-all-dev
fi
if ! (test -f /usr/local/include/gtsam/config.h || test -f /usr/include/gtsam/config.h); then
  # Pin the same GTSAM revision as the verified x86 development environment.
  sudo apt-get update
  sudo apt-get install -y libboost-all-dev
  src=$(mktemp -d)
  trap 'rm -rf -- "$src"' EXIT
  git init -q "$src"
  git -C "$src" fetch --depth=1 https://github.com/borglab/gtsam.git c57988fe554e7213c77fe379c1d7c483de26ad33
  git -C "$src" checkout -q --detach FETCH_HEAD
  cmake -S "$src" -B "$src/build" -DCMAKE_BUILD_TYPE=Release \
    -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_WITH_TBB=OFF \
    -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=OFF
  cmake --build "$src/build" --parallel 2
  sudo cmake --install "$src/build"
  sudo ldconfig
fi
cache="${XDG_CACHE_HOME:-$HOME/.cache}/m20-pct/navigation"
source_id=$(find pct/preprocess/upstream/planner pct/preprocess/planner.cc pct/preprocess/build_planner.sh \
  -type f ! -path '*/__pycache__/*' -print0 | sort -z | xargs -0 sha256sum | sha256sum)
if [[ ! -f "$cache/source-id" || $(cat "$cache/source-id") != "$source_id" || ! -x "$cache/planner-v1" ]]; then
  bash pct/preprocess/build_planner.sh
  printf '%s\n' "$source_id" > "$cache/source-id"
fi
"$cache/planner-v1" --version
PYTHONPATH=UI/server python3 -c 'import map_route_editor, m20_pct; print(m20_pct._worker())'
