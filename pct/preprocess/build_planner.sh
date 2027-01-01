#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Standalone executable. Keep third-party CMake output outside the ROS workspace.
set -euo pipefail
unset LD_LIBRARY_PATH
cd "$(dirname "$0")"
dest="${XDG_CACHE_HOME:-$HOME/.cache}/m20-pct/navigation"
mkdir -p "$dest"
exec 9>"$dest/.build"
flock 9
stage="$(mktemp -d "$dest/build.XXXXXXXX")"
trap 'rm -rf -- "$stage"' EXIT
export src="$stage/planner"
cp -R upstream/planner "$src"
cp planner.cc "$stage/"
cd "$stage"
jobs="${M20_PCT_BUILD_JOBS:-2}"
export eigen=/usr/include/eigen3
# Some factory GTSAM builds use their bundled Eigen. Its ABI must match.
if [[ -f /usr/local/include/gtsam/config.h ]] &&
   ! grep -q '^#define GTSAM_USE_SYSTEM_EIGEN' /usr/local/include/gtsam/config.h; then
  eigen=/usr/local/include/gtsam/3rdparty/Eigen
  test -f "$eigen/Eigen/Core"
fi
cmake -S "$src/osqp" -B qbuild -DCMAKE_INSTALL_PREFIX="$stage/local" \
  -DCMAKE_BUILD_TYPE=Release -DENABLE_MKL_PARDISO=OFF -DUNITTESTS=OFF
cmake --build qbuild --target install --parallel "$jobs"
gp=planner/trajectory_optimization/gpmp_optimizer
sources=(planner.cc planner/a_star/a_star_search.cc planner/map_manager/dense_elevation_map.cc
  "$gp"/gpmp_optimizer.cc "$gp"/factors/*.cc "$gp"/interpolator/wnoj_trajectory_interpolator.cc
  planner/trajectory_optimization/height_smoother/height_smoother.cc
  planner/common/smoothing/{*1d*,affine_constraint,polynomialxd}.cc
  planner/common/smoothing/solver/osqp/osqp_interface.cc planner/common/smoothing/utils/math.cc)
printf '%s\n' "${sources[@]}" | xargs -P "$jobs" -n 1 bash -c '
  g++ -std=c++17 -O2 -DNDEBUG -fno-strict-aliasing -Ilocal/include -Iplanner -I"$eigen" \
      -c "$0" -o "$(basename "$0" .cc).o"'
g++ ./*.o local/lib/libosqp.a -L"/usr/local/lib/$(gcc -dumpmachine)" -lgtsam -lboost_serialization -o planner.bin
./planner.bin --version
mv -f planner.bin "$dest/planner-v1"
