#!/bin/bash
# Stage 1 (prepare, no effect on running teleop):  bash deploy_payload_20261220.sh prepare
# Stage 2 (select; takes effect at next teleop restart): bash deploy_payload_20261220.sh switch
# Rollback (to the J7-4340 release without payload): bash deploy_payload_20261221.sh rollback
# Claude 2026-12-21, user-approved. Base = J7 DM4340 release (NEVER roll back to a 4310 release).
set -eo pipefail
REL=/home/nvidia/openarm-act-eval/driver-releases
SRC=$REL/hand806_rightG1_j7dm4340_20261221/install
DST=$REL/hand806_rightG1_j7dm4340_payload_20261221/install
LINK=/home/nvidia/dev/openarm-remote-harvest/ros2_robot/install_act_saved_start
STAGE=/home/nvidia/claude_changes_20261219/payload_20261221
LOG=/home/nvidia/claude_changes_20261219/改动记录.txt
HOMEDIR=/home/nvidia/openarm_payload_comp
note() { echo "[$(date '+%F %T')] $*" | tee -a "$LOG"; }

prepare() {
  [ -d "$SRC" ] || { echo "missing $SRC"; exit 1; }
  [ -e "$DST" ] && { echo "$DST already exists (remove or rename it first)"; exit 1; }
  mkdir -p "$(dirname "$DST")"
  cp -a "$SRC" "$DST"
  PK="$DST/remote_teleop_runtime/lib/python3.10/site-packages/remote_teleop_runtime"
  install -m 644 "$STAGE/payload_comp.py" "$PK/payload_comp.py"
  install -m 755 "$STAGE/right-payload-comp" "$DST/remote_teleop_runtime/lib/remote_teleop_runtime/right-payload-comp"
  Y="$DST/remote_teleop_runtime/share/remote_teleop_runtime/config/bimanual_follower.yaml"
  L="$DST/remote_teleop_runtime/share/remote_teleop_runtime/launch/bimanual_follower.launch.py"
  python3 - "$Y" "$L" <<'PY'
import sys, yaml
y, l = sys.argv[1], sys.argv[2]
s = open(y).read()
assert "force_feedback" not in s, "yaml already mentions force_feedback"
if not s.endswith("\n"):
    s += "\n"
s += """    # 2026-12-21 Claude (user-approved): right-arm log payload compensation.
    # right_payload_comp publishes alpha*G_log(q) on the right topic; the
    # controller adds it like haptics (per-joint clamp, low-pass, zero after
    # 0.1 s without messages, zero during ACT and saved-pose return).
    # Nothing publishes the left topic, so the left arm is unchanged.
    force_feedback_enabled: true
    force_feedback_scale: 1.0
    force_feedback_filter_alpha: 0.05
    force_feedback_timeout_s: 0.1
    force_feedback_max_torque: [7.5, 7.5, 5.0, 6.0, 3.0, 3.0, 5.0]
    right_force_feedback_topic: /follower/right_arm/payload_torque
    left_force_feedback_topic: /follower/left_arm/payload_torque_unused
"""
p = yaml.safe_load(s)["/**"]["ros__parameters"]
assert p["force_feedback_enabled"] is True and p["right_kp"][6] == 30.0 and p["right_j7_dm4340"] is True, p
open(y, "w").write(s)
t = open(l).read()
anchor = 'Node(package="remote_teleop_runtime", executable="remote-teleop-follower",'
assert t.count(anchor) == 1, "launch anchor not found exactly once"
assert "right-payload-comp" not in t
add = ('Node(package="remote_teleop_runtime", executable="right-payload-comp",\n'
       '             name="right_payload_comp", output="screen"),  # 2026-12-21 Claude payload comp\n'
       '        ')
t = t.replace(anchor, add + anchor)
compile(t, l, "exec")
open(l, "w").write(t)
print("yaml + launch patched")
PY
  mkdir -p "$HOMEDIR"
  [ -e "$HOMEDIR/config.json" ] && cp -a "$HOMEDIR/config.json" "$HOMEDIR/config.json.bak_$(date +%H%M%S)"
  install -m 644 "$STAGE/config.json" "$HOMEDIR/config.json"
  rm -f "$HOMEDIR/ENABLE"            # start disabled: publishes zeros
  # self-test in a clean ROS environment
  ( set +u; source /opt/ros/humble/setup.bash; source "$DST/setup.bash"
    python3 - <<'PY'
import remote_teleop_runtime.payload_comp as P, math
q = [math.radians(v) for v in (-25.0, -0.7, -0.9, 102.5, -0.1, 15.2, 18.1)]
g = P.log_gravity(q, 0.85, [0, 0, 0.356])
ref = [3.83, -0.73, -0.39, 4.62, 0.71, 0.20, 2.94]
assert all(abs(a - b) < 0.01 for a, b in zip(g, ref)), g
c = P.PayloadCompensator()
for k in range(300):
    t = k * 0.004; c.on_command(t, q, 0.0); tau, _ = c.step(t, q, [0]*7, 0.0005, 2.5)   # empty close
assert not c.holding and c.alpha == 0.0
print("payload_comp self-test OK", [round(v, 2) for v in g])
PY
    ros2 pkg executables remote_teleop_runtime | grep -q right-payload-comp && echo "executable registered OK" )
  note "payload prepare: $DST built from $SRC (+payload_comp.py, right-payload-comp, yaml force_feedback, launch node); ENABLE absent"
}

switch() {
  [ -d "$DST" ] || { echo "run prepare first"; exit 1; }
  [ "$(readlink -f "$LINK")" = "$(readlink -f "$SRC")" ] || { echo "link is not the J7-4340 release; stop"; exit 1; }
  readlink "$LINK" > /home/nvidia/claude_changes_20261219/install_act_saved_start.before_payload
  ln -sfn "$DST" "$LINK"
  note "payload switch: $LINK -> $(readlink "$LINK") (was $(cat /home/nvidia/claude_changes_20261219/install_act_saved_start.before_payload)); restart teleop from the master to load"
}

rollback() {
  rm -f "$HOMEDIR/ENABLE"
  ln -sfn "$SRC" "$LINK"
  note "payload rollback: $LINK -> $(readlink "$LINK"); ENABLE removed; restart teleop from the master"
}

case "$1" in
  prepare) prepare ;;
  switch) switch ;;
  rollback) rollback ;;
  *) echo "usage: $0 prepare|switch|rollback"; exit 2 ;;
esac
