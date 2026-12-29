#!/usr/bin/env bash
set -eo pipefail
cd /eval
# Local copies only. Pinned BIEVR c604b70 and Debian arm64 Ceres runtime.
sha256sum -c mapper/deps.sha256
mkdir -p dep obj
for f in deps/*.deb; do dpkg-deb -x "$f" dep; done
set -e
mkdir -p obj
export CXXFLAGS="-std=c++20 -fconcepts -O3 -DNDEBUG -DMODE_LPP -I BIEVR-LIO/BIEVR/include -isystem /usr/include/eigen3 -isystem dep/usr/include -pthread"
function build_group() {
  local cpu=$1
  shift
  for src in "$@"; do
    echo "Building $src on $cpu"
    taskset -c "$cpu" g++ $CXXFLAGS -c "BIEVR-LIO/BIEVR/src/$src.cpp" -o "obj/$src.o" || return 1
  done
}

for src in BIEVR-LIO/BIEVR/src/*.cpp; do
  name=$(basename "$src" .cpp)
  build_group 5 "$name"
done
set -e
source /opt/ros/humble/setup.bash
export LD_LIBRARY_PATH=/eval/dep/usr/lib/aarch64-linux-gnu:/eval/dep/usr/lib/aarch64-linux-gnu/atlas:${LD_LIBRARY_PATH:-}
set -e
mkdir -p obj
export CXXFLAGS="-std=c++20 -fconcepts -O3 -DNDEBUG -DMODE_LPP -I BIEVR-LIO/BIEVR/include -isystem /usr/include/eigen3 -isystem dep/usr/include -pthread"

INC=$(printf ' -idirafter %s' /opt/ros/humble/include/*/)
taskset -c 5 g++ -fmax-errors=4 $CXXFLAGS $INC -I BIEVR-LIO/interfaces/ros_common/include -idirafter /opt/ros/humble/include mapper/front.cpp obj/*.o -Ldep/usr/lib/aarch64-linux-gnu -L/opt/ros/humble/lib -lceres -lglog -lgflags -ltbb -lsqlite3 -lyaml-cpp -lrclcpp -lrcutils -lrmw -lnav_msgs__rosidl_typesupport_cpp -lsensor_msgs__rosidl_typesupport_cpp -lrosidl_runtime_c -o mapper_front >comp.log 2>&1 || { head -20 comp.log; exit 1; }
cp mapper_front mapper_live
ldd mapper_front |grep 'not found' || true

set -e
taskset -c 6 g++ -std=c++20 -isystem /usr/include/eigen3 -DNDEBUG -O3 -fmax-errors=3 mapper/graph.cpp -o mapper_graph >graph_build.log 2>&1 || { head -15 graph_build.log;exit 1; }
