#!/usr/bin/env bash
# In the Humble container, or in a ROS 2 Humble development shell.
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
export MAKEFLAGS="${MAKEFLAGS:--j2}"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
colcon build --base-paths m20 scan_planner --executor sequential \
    --cmake-args -DCMAKE_BUILD_TYPE=Release "-DBUILD_TESTING=${BUILD_TESTING:-OFF}"
