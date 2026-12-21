#!/bin/bash
# Right follower J7 = DM-J4340-2EC: build + assemble a follower release on the Jetson.
# Claude, 2026-12-21.  Usage:  bash j7dm4340_release.sh check|build|assemble|switch|status
#   check     read-only: host, running link, source hashes, build tools, teleop idle
#   build     copy the controller source to a private workspace, apply the 3-file patch,
#             colcon-build openarm_gravity_pd_control only (no hardware access)
#   assemble  new release = copy of the running G1 install + rebuilt controller lib
#             + yaml: right_j7_dm4340 true, right_velocity_feedback_scale[6] 2.5
#   switch    point install_act_saved_start at the new release (needs verified J7 zero)
# There is NO rollback to a 4310 release: with the 4340 fitted it would drive J7 with
# torque x2.8.  To stop, stop teleop.  (Old releases are left untouched.)
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
REL=/home/nvidia/openarm-act-eval/driver-releases
G1=$REL/hand806_rightG1_20261219/install
SRC_PKG=$REL/review-20261206.UcNwWaVl/calibrated-overlay/ros2_robot/src/openarm_gravity_pd_control
NEW=$REL/hand806_rightG1_j7dm4340_20261221
WS=/home/nvidia/claude_changes_20261219/j7dm4340_ws
LINK=/home/nvidia/dev/openarm-remote-harvest/ros2_robot/install_act_saved_start
# The running controller links this STATIC openarm_can (source = junior's baseline/can), not the
# system libopenarm_can.so 1.4.1.  Same as the original calibrated-overlay build.
CAN_DIR=/home/nvidia/openarm_robot/ros2_robot/install/openarm_can/lib/cmake/OpenArmCAN
CAN_SRC=/home/nvidia/openarm_robot/ros2_robot/src/openarm_can
NOTE=/home/nvidia/claude_changes_20261219/改动记录.txt
ZSTATE=/home/nvidia/claude_changes_20261219/j7_zero/state.json
OLD_BIN_SHA=79bfc847de4661e74ce009c6e38a4e71b41758cc426a36adc5ae7458ed410538   # junior: 12-18 controller

declare -A BASE=(
  [include/openarm_gravity_pd_control/arm_controller.hpp]=4895fa43c898c65c4c27d6c3b169b3fa0d068a4c55b99de1b0f4bfe475307283
  [src/arm_controller.cpp]=75cc2aaa682e47360d7ae0d1c9b83c69507b36c0c02a37ca86685be7df4dfa55
  [src/openarm_gravity_pd_node.cpp]=f26dce3bf18a707904dbff27e23cd9f10d327da7efcd975a30581e938b39b179
  [CMakeLists.txt]=71f3694d0703c2f08f778f170ce8cd236f6a98a2bef4bf84ae6cdac937bbc7e3
  [package.xml]=6b0d37e596dbc4d176ffdcaab364d9941ca417ec03ae9a17f34454b3495e5a64
)
declare -A NEWF=(
  [include/openarm_gravity_pd_control/arm_controller.hpp]=arm_controller.hpp
  [src/arm_controller.cpp]=arm_controller.cpp
  [src/openarm_gravity_pd_node.cpp]=openarm_gravity_pd_node.cpp
)

sha() { sha256sum "$1" | cut -d' ' -f1; }
busy() { pgrep -af 'openarm_gravity_pd|remote-teleop|bimanual_follow|j7_zero_tool' | grep -v -e pgrep -e 'j7dm4340_release.sh' || true; }
yaml_of() { echo "$1/remote_teleop_runtime/share/remote_teleop_runtime/config/bimanual_follower.yaml"; }
note() { echo "$(date '+%F %T') [j7dm4340] $*" >> "$NOTE"; }

do_check() {
  echo "host $(hostname) $(uname -m)"; [ "$(hostname)" = nvidia-desktop ] || { echo "wrong host"; exit 1; }
  echo "link -> $(readlink -f "$LINK")"
  [ "$(readlink -f "$LINK")" = "$(readlink -f "$G1")" ] && echo "  = G1 release (expected)" || echo "  !! not the G1 release"
  local bad=0
  for f in "${!BASE[@]}"; do
    h=$(sha "$SRC_PKG/$f" 2>/dev/null || echo missing)
    [ "$h" = "${BASE[$f]}" ] && echo "src OK   $f" || { echo "src DIFF $f ($h)"; bad=1; }
  done
  for f in "${!NEWF[@]}"; do
    [ "$(sha "$HERE/patch/base/${NEWF[$f]}")" = "${BASE[$f]}" ] || { echo "local base copy mismatch $f"; bad=1; }
  done
  bin=$(find "$G1/openarm_gravity_pd_control/lib" -type f -name 'openarm_gravity_pd_node' 2>/dev/null | head -1)
  echo "running controller binary: ${bin:-not found}"
  [ -n "$bin" ] && { [ "$(sha "$bin")" = "$OLD_BIN_SHA" ] && echo "  sha = 12-18 controller (matches junior's record)" || echo "  sha $(sha "$bin") (differs from junior's record)"; }
  echo "lib dir:"; ls -la "$G1/openarm_gravity_pd_control/lib/" 2>/dev/null | head; ls "$G1/openarm_gravity_pd_control/lib/openarm_gravity_pd_control" 2>/dev/null
  cache=$(find "$REL/review-20261206.UcNwWaVl" -path '*openarm_gravity_pd_control/CMakeCache.txt' 2>/dev/null | head -1)
  echo "original CMakeCache: ${cache:-none}"; [ -n "$cache" ] && grep -E '^CMAKE_BUILD_TYPE|^CMAKE_CXX_FLAGS:' "$cache" || true
  for t in colcon cmake g++ make; do printf '%-7s %s\n' "$t" "$(command -v $t || echo MISSING)"; done
  [ -f /opt/ros/humble/setup.bash ] && echo "ROS humble OK" || echo "ROS humble MISSING"
  grep -rl 'right_velocity_feedback_scale' "$G1" 2>/dev/null | sed 's/^/scale param in: /'
  df -h /home | tail -1
  b=$(busy); echo "teleop/controller processes: ${b:-none}"
  [ -f "$ZSTATE" ] && echo "J7 zero state: $(cat "$ZSTATE" | tr -d '\n' | cut -c1-400)" || echo "J7 zero state: none yet"
  [ $bad = 0 ] && echo "CHECK OK" || { echo "CHECK FAILED"; exit 1; }
}

do_build() {
  for f in "${!BASE[@]}"; do [ "$(sha "$SRC_PKG/$f")" = "${BASE[$f]}" ] || { echo "source changed: $f"; exit 1; }; done
  [ "$(sha "$CAN_SRC/include/openarm/damiao_motor/dm_motor_constants.hpp")" = 8b5ca97bf24df16e9828f8e033c882708fc15d41e1d438e84711d8c610625f48 ] \
    && [ "$(sha "$CAN_SRC/src/openarm/damiao_motor/dm_motor_control.cpp")" = 56e0b6a2a93b176dd21cbd7d3896105be4ecb60e5a00e35dea29a271e5e59cf1 ] \
    && [ -f "$CAN_DIR/OpenArmCANConfig.cmake" ] || { echo "openarm_can workspace differs from the junior's baseline"; exit 1; }
  rm -rf "$WS"; mkdir -p "$WS/src"
  cp -a "$SRC_PKG" "$WS/src/"
  P="$WS/src/openarm_gravity_pd_control"
  for f in "${!NEWF[@]}"; do cp "$HERE/patch/new/${NEWF[$f]}" "$P/$f"; done
  BT=Release
  cache=$(find "$REL/review-20261206.UcNwWaVl" -path '*openarm_gravity_pd_control/CMakeCache.txt' 2>/dev/null | head -1)
  if [ -n "$cache" ]; then t=$(grep '^CMAKE_BUILD_TYPE' "$cache" | cut -d= -f2); [ -n "$t" ] && BT=$t; fi
  echo "build type $BT"
  set +eu
  source /opt/ros/humble/setup.bash
  source "$G1/setup.bash"
  set -e
  cd "$WS"
  OVR=""; colcon build --help 2>/dev/null | grep -q -- '--allow-overriding' && OVR="--allow-overriding openarm_gravity_pd_control"
  nice -n 10 colcon build --packages-select openarm_gravity_pd_control $OVR \
      --cmake-args -DCMAKE_BUILD_TYPE="$BT" -DBUILD_TESTING=OFF -DOpenArmCAN_DIR="$CAN_DIR" 2>&1 | tee "$WS/build.log" | tail -25
  b=$(find "$WS/install/openarm_gravity_pd_control/lib" -type f -name openarm_gravity_pd_node | head -1)
  [ -n "$b" ] || { echo "BUILD FAILED (no binary)"; exit 1; }
  L="$WS/install/openarm_gravity_pd_control/lib"
  dyn=$(ldd "$b" || true); syms=$(nm -C "$b" || true)
  if [[ "$dyn" == *openarm_can* ]]; then echo "linked the system libopenarm_can (wrong library)"; exit 1; fi
  [[ "$syms" == *"Motor::get_limit_param"* ]] || { echo "static openarm_can not linked in"; exit 1; }
  grep -q "OpenArmCAN_DIR.*=$CAN_DIR" "$WS/build/openarm_gravity_pd_control/CMakeCache.txt" || { echo "wrong OpenArmCAN_DIR"; exit 1; }
  grep -rac 'J7 wire table' "$L" >/dev/null && grep -rac 'right_j7_dm4340' "$L" >/dev/null && grep -rac 'outside its travel' "$L" >/dev/null \
    && echo "BUILD OK: $b $(sha "$b")" || { echo "patch strings not found in build"; exit 1; }
  note "built patched openarm_gravity_pd_control in $WS (base = calibrated-overlay source)"
}

do_assemble() {
  [ -d "$WS/install/openarm_gravity_pd_control/lib" ] || { echo "run build first"; exit 1; }
  [ -e "$NEW" ] && { echo "$NEW exists; remove it by hand first if you mean to redo"; exit 1; }
  mkdir -p "$NEW"; cp -a "$G1" "$NEW/install"
  rm -rf "$NEW/install/openarm_gravity_pd_control/lib"
  cp -a "$WS/install/openarm_gravity_pd_control/lib" "$NEW/install/openarm_gravity_pd_control/lib"
  echo "share/ differences between rebuilt package and G1 (kept G1's share):"
  diff -rq "$WS/install/openarm_gravity_pd_control/share" "$G1/openarm_gravity_pd_control/share" || true
  Y=$(yaml_of "$NEW/install")
  python3 - "$Y" <<'PY'
import re, sys, yaml
p = sys.argv[1]; s = open(p, encoding='utf-8').read()
m = re.search(r'^(\s*)right_velocity_feedback_scale:\s*\[([^\]]*)\]\s*$', s, re.M)
assert m and s.count('right_velocity_feedback_scale:') == 1, 'scale line'
v = [float(x) for x in m.group(2).split(',')]
assert len(v) == 8 and abs(v[6] - 5/3) < 1e-6, v
v[6] = 2.5
ind = m.group(1)
line = (f"{ind}# 2026-12-21 Claude: right J7 = DM-J4340-2EC (registers VMAX 20, TMAX 28) -> DM4340 table,\n"
        f"{ind}# velocity x2.5 like J3/J4. Left arm unchanged.\n"
        f"{ind}right_velocity_feedback_scale: [{', '.join(repr(x) for x in v)}]\n"
        f"{ind}right_j7_dm4340: true")
assert 'j7_dm4340' not in s
s = s[:m.start()] + line + s[m.end():]
open(p, 'w', encoding='utf-8').write(s)
P = yaml.safe_load(s)['/**']['ros__parameters']
assert P['right_j7_dm4340'] is True and P['right_velocity_feedback_scale'][6] == 2.5
assert abs(P['left_velocity_feedback_scale'][6] - 5/3) < 1e-6 and 'left_j7_dm4340' not in P
print('yaml OK; right_kp =', P.get('right_kp'), 'right_kd =', P.get('right_kd'))
PY
  grep -n 'MAX_TRACKING_ERROR_RAD_RIGHT' -r "$NEW/install/remote_teleop_runtime" | head -2
  note "assembled $NEW (copy of G1 + patched controller lib + yaml j7_dm4340); link NOT switched"
  echo "ASSEMBLE OK: $NEW"
}

do_switch() {
  [ -d "$NEW/install" ] || { echo "assemble first"; exit 1; }
  b=$(busy); [ -z "$b" ] || { echo "teleop/controller running, stop it first: $b"; exit 1; }
  python3 - "$ZSTATE" <<'PY' || { [ "$FORCE" = 1 ] || { echo "J7 zero not verified (set FORCE=1 to override)"; exit 1; }; }
import json, sys
st = json.load(open(sys.argv[1]))
z = st.get('zero', {}); v = st.get('verify', [])
ok = z.get('written') and abs(z.get('reading_after_deg', 9)) <= 0.05 and v and abs(v[-1]['deg']) <= 0.5
print('zero', z, 'last verify', v[-1] if v else None)
sys.exit(0 if ok else 1)
PY
  cur=$(readlink "$LINK")
  [ -e "$LINK.before_j7dm4340" ] || ln -sfn "$cur" "$LINK.before_j7dm4340"
  ln -sfn "$NEW/install" "$LINK"
  note "switched $LINK -> $NEW/install (was $cur)"
  echo "SWITCH OK: $(readlink -f "$LINK")"
}

do_status() {
  echo "link -> $(readlink -f "$LINK")"
  [ -f "$(yaml_of "$LINK")" ] && grep -n 'j7_dm4340\|right_velocity_feedback_scale' "$(yaml_of "$LINK")"
  b=$(busy); echo "processes: ${b:-none}"
}

case "$1" in
  check) do_check ;; build) do_build ;; assemble) do_assemble ;; switch) do_switch ;; status) do_status ;;
  *) echo "usage: $0 check|build|assemble|switch|status"; exit 1 ;;
esac
