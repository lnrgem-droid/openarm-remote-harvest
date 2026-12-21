#!/usr/bin/env bash
# Build in a separate directory. Never source or launch a node.
set -euo pipefail
src=$(realpath "${1:?provide the Jetson teleop repository}")
overlay=${2:?provide a NEW staging directory}
here=$(cd -- "$(dirname -- "$0")" && pwd)
mkdir -m 700 "$overlay"
cd "$overlay"
mkdir -p ros2_robot/src
cp -a "$src"/ros2_robot/src/{remote_teleop_runtime,openarm_gravity_pd_control} ros2_robot/src/
can_prefix=${OPENARM_CAN_PREFIX:-"$HOME/openarm_robot/ros2_robot/install/openarm_can"}
can_archive="$can_prefix/lib/libopenarm_can.a"
can_cmake="$can_prefix/lib/cmake/OpenArmCAN"
test -f "$can_archive" && test -f "$can_cmake/OpenArmCANConfig.cmake" || {
  echo "找不到标定对应的 OpenArmCAN 构建，请核对 OPENARM_CAN_PREFIX。" >&2
  exit 1
}
git apply --check "$here/jetson-follower.patch"
git apply "$here/jetson-follower.patch"
cp "$here/jog_driver_guard.hpp" ros2_robot/src/openarm_gravity_pd_control/include/openarm_gravity_pd_control/
c++ -std=c++17 -Wall -Wextra -Werror "$here/test_driver_guard.cpp" -o test-driver-guard
./test-driver-guard
pkg=ros2_robot/src/remote_teleop_runtime/remote_teleop_runtime
cp "$here/follower_jog.py" "$here/../geometry.py" "$here/../cell95.json" "$pkg/"
sed 's/^from geometry import/from .geometry import/' "$here/../site_config.py" > "$pkg/site_config.py"
cmp "$pkg/follower_jog.py" "$here/follower_jog.py"
cmp "$pkg/geometry.py" "$here/../geometry.py"
cmp "$pkg/cell95.json" "$here/../cell95.json"
cmp "$here/jog_driver_guard.hpp" ros2_robot/src/openarm_gravity_pd_control/include/openarm_gravity_pd_control/jog_driver_guard.hpp
grep -Fq 'self.act = JogAuthority(' "$pkg/follower.py"
grep -Fq 'self.act.observed(' "$pkg/follower.py"
grep -Fq 'self.act.request(' "$pkg/follower.py"
grep -Fq 'self.act.arbitrate(' "$pkg/follower.py"
python3 -m compileall -q "$pkg"
set +u
source /opt/ros/humble/setup.bash
if [[ ${3:-} == --offline-build ]]; then
  export PYTHONPATH="$src/ros2_robot/src/remote_teleop_protocol:$src/ros2_robot/src/remote_teleop_follower_safety:$PYTHONPATH"
else
  source "$src/ros2_robot/install/setup.bash"
fi
set -u
control=ros2_robot/src/openarm_gravity_pd_control
c++ -std=c++17 -Wall -Wextra -Werror -I"$control/include" -I"$can_prefix/include" \
  "$control/test/velocity_feedback_test.cpp" "$can_archive" -o test-velocity-feedback
./test-velocity-feedback
colcon build --base-paths ros2_robot/src --packages-select openarm_gravity_pd_control remote_teleop_runtime --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release "-DOpenArmCAN_DIR=$can_cmake"
grep -Fq -- "$can_archive" build/openarm_gravity_pd_control/CMakeFiles/openarm_gravity_pd_node.dir/link.txt
