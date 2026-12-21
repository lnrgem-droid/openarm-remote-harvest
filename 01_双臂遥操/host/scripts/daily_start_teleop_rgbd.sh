#!/usr/bin/env bash
# Daily operator entrypoint: teleoperation + RGB-D preview.
# Recording is started only by the operator button in the preview window.
set -euo pipefail

ssh() { command ssh -o ConnectTimeout=5 -o ServerAliveInterval=2 -o ServerAliveCountMax=2 "$@"; }

TELEOP_ROOT="/home/openarm/dev/openarm-remote-harvest"
RGBD_ROOT="/home/openarm/dev/openarm-rgbd-preview"
# The existing desktop launcher intentionally keeps its original console as the
# default.  A second desktop launcher can select an operator-focused console
# without duplicating (and eventually diverging from) this safety-critical
# startup sequence.
COLLECTION_CONSOLE="${OPENARM_COLLECTION_CONSOLE:-$RGBD_ROOT/scripts/rgbd_collection_console.py}"
COLLECTION_CONSOLE_EXTRA_ARGS="${OPENARM_COLLECTION_CONSOLE_EXTRA_ARGS:-}"
COLLECTION_PYTHON="${OPENARM_COLLECTION_PYTHON:-/home/openarm/miniconda3/bin/python}"
JETSON_HOST="${JETSON_HOST:-openarm-jetson}"
PEER_IP="${PEER_IP:-192.0.2.2}"
JETSON_ROOT="${JETSON_ROOT:-/home/nvidia/dev/openarm-remote-harvest}"
FOLLOWER_RIGHT_CAN="${FOLLOWER_RIGHT_CAN:-can1}"
FOLLOWER_LEFT_CAN="${FOLLOWER_LEFT_CAN:-can2}"
RECORDER_PYTHON="${OPENARM_RECORDER_PYTHON:-/home/nvidia/miniconda3/envs/lerobot/bin/python}"
TEST_HOST_MODE="${OPENARM_TEST_HOST_MODE:-false}"
LOG_DIR="/tmp/openarm-daily-start"
HOST_CAN_SETUP="$TELEOP_ROOT/ros2_robot/install/openarm_can/bin/openarm-can-configure-socketcan"
JETSON_CAN_SETUP="${OPENARM_REMOTE_CAN_SETUP:-/home/nvidia/openarm_robot/ros2_robot/install/openarm_can/bin/openarm-can-configure-socketcan}"
START_LOCK="/tmp/openarm-daily-teleop.lock"
TELEOP_CORE="$TELEOP_ROOT/scripts/run_bimanual_remote_feedback.sh"
TELEOP_SERVICE="${OPENARM_TELEOP_SERVICE:-openarm-remote-teleop.service}"
TELEOP_SERVICE_SOURCE="${OPENARM_TELEOP_SERVICE_SOURCE:-$TELEOP_ROOT/scripts/systemd/$TELEOP_SERVICE}"
TELEOP_SERVICE_DEST="$HOME/.config/systemd/user/$TELEOP_SERVICE"
mkdir -p "$LOG_DIR"

exec 9>"$START_LOCK"
if ! flock -n 9; then
  echo "ERROR: 已有一个 OpenArm 启动或遥操流程正在运行，请勿重复点击。" >&2
  exit 4
fi

say() { printf '\n=== %s ===\n' "$*"; }

teleop_status() {
  /usr/bin/python3 "$TELEOP_ROOT/scripts/read_remote_teleop_status.py" --peer "$JETSON_HOST" 2>/dev/null || true
}

status_is_healthy_running() {
  /usr/bin/python3 "$TELEOP_ROOT/scripts/check_remote_running_status.py" <<<"$1"
}

status_is_safe_to_reuse() {
  # Position error alone cannot prove the motors are powered. More importantly,
  # a held/contact-loaded arm must NEVER cause opening the UI to re-home it.
  /usr/bin/python3 "$TELEOP_ROOT/scripts/check_remote_running_status.py" \
    --max-tracking-error-rad 0.20 \
    --health-report /tmp/openarm-remote-teleop/live-health.json \
    --startup-report /tmp/openarm-remote-teleop/alignment-following.json "${@:2}" <<<"$1"
}

refresh_healthy_running_status() {
  local attempt
  for attempt in $(seq 1 12); do
    status="$(teleop_status)"
    if status_is_safe_to_reuse "$status"; then
      return 0
    fi
    sleep 0.5
  done
  return 1
}

recover_restarted_peer() {
  # Return 1: not an eligible reboot/disabled timeout; 2: cancelled/unavailable;
  # 3: evidence changed after confirmation. Do not turn cancellation into a
  # generic CAN/control failure in the caller.
  local report="$LOG_DIR/recovery-evidence.json" confirmation boot_before boot_after read_status
  local recovery_code identity_before identity_after
  /usr/bin/python3 "$TELEOP_ROOT/scripts/inspect_teleop_recovery.py" \
    --jetson "$JETSON_HOST" --output "$report" >/dev/null || return 1
  /usr/bin/python3 -c 'import json,sys; r=json.load(open(sys.argv[1])); print("恢复检查："+r["reason"]); sys.exit(not r["confirmation_required"])' "$report" || return 1
  boot_before="$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["evidence"]["remote"]["boot_id"])' "$report")"
  recovery_code="$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["code"])' "$report")"
  identity_before="$(/usr/bin/python3 -c 'import json,sys; r=json.load(open(sys.argv[1])); e=r["evidence"]; print(json.dumps([r["code"],e.get("host_service_pid"),(e.get("host_unit") or {}).get("InvocationID"),e["remote"].get("process_identities"),(e["remote"].get("status") or {}).get("leader_session_id"),(e.get("power_down_receipt") or {}).get("shutdown_id")],sort_keys=True))' "$report")"
  if [[ "$recovery_code" == HEALTH_LATCH_CONFIRM ]]; then
    echo '当前电机已使能，但后台曾记录本会话反馈异常；现在的 ENABLED 不会抹掉历史锁定。'
    echo '本次恢复将建立新会话，四条机械臂会重新归位、对齐；不会直接清除旧锁定。'
  elif [[ "$recovery_code" == OPERATOR_POWER_DOWN_CONFIRM ]]; then
    echo '检测到上次通过“机械臂下电”完成的正常失能记录。Jetson保持开机，旧控制进程仍保留下电后的故障状态。'
    echo '这不等于新的CAN硬件故障，也不能直接复用旧会话；确认后将重新使能、归位、对齐。'
    echo '已保存的右臂采摘起始位不会删除；本次不会自动回到该保存位置。'
  elif [[ "$recovery_code" == DISABLED_TIMEOUT_CONFIRM ]]; then
    echo '机械臂已重新上电或失能，但电脑还保留旧超时会话；这不是新的启动成功状态。'
    echo '确认恢复将清理旧会话及左/右保持任务，重新使能并让四臂回程序初始位。'
    echo '已保存的右臂采摘起始位不会删除；本次不会自动回到该保存位置。'
  else
    echo '这不是普通网线重连：Jetson已经重启，主机保留的是失效会话。'
  fi
  echo '现在不能遥操。恢复会让四臂重新归位，不会续录旧episode。'
  echo '【等待你的确认，不是卡住】确认无夹持物、四臂路径安全、急停可用后，点击此终端，输入 r 或“恢复”并回车。'
  echo '60秒内未确认将取消；此时不能遥操。其他输入也会取消，不会重新归位。'
  if read -r -t 60 confirmation; then
    case "$confirmation" in
      r|R|恢复) ;;
      *) echo '已取消恢复：输入未匹配 r / 恢复。本次未重新归位，也未进入遥操。'; return 2 ;;
    esac
  else
    read_status=$?
    if (( read_status > 128 )); then
      echo '已取消恢复：60秒内未完成确认（或等待被中断）。本次未重新归位。'
    else
      echo '已取消恢复：终端输入已结束或不可读取（EOF），未获得确认。本次未重新归位。'
    fi
    return 2
  fi
  echo '已收到恢复确认，正在重新核实电机、Jetson和录制状态；请等待，暂不能遥操。'
  /usr/bin/python3 "$TELEOP_ROOT/scripts/inspect_teleop_recovery.py" \
    --jetson "$JETSON_HOST" --output "$report" >/dev/null || { echo 'ERROR: 二次恢复检查失败，不重新归位。' >&2; return 3; }
  boot_after="$(/usr/bin/python3 -c 'import json,sys; r=json.load(open(sys.argv[1])); print(r["evidence"]["remote"]["boot_id"]); sys.exit(not r["confirmation_required"])' "$report")" || { echo "ERROR: 确认期间恢复条件发生变化，不重新归位。详情：$report" >&2; return 3; }
  [[ "$boot_before" == "$boot_after" ]] || { echo 'ERROR: 确认期间Jetson再次重启，取消恢复。' >&2; return 3; }
  identity_after="$(/usr/bin/python3 -c 'import json,sys; r=json.load(open(sys.argv[1])); e=r["evidence"]; print(json.dumps([r["code"],e.get("host_service_pid"),(e.get("host_unit") or {}).get("InvocationID"),e["remote"].get("process_identities"),(e["remote"].get("status") or {}).get("leader_session_id"),(e.get("power_down_receipt") or {}).get("shutdown_id")],sort_keys=True))' "$report")"
  [[ "$identity_before" == "$identity_after" ]] || { echo 'ERROR: 确认期间控制会话或恢复类型改变，请重新检查后确认，不重新归位。' >&2; return 3; }
  if [[ "$recovery_code" == OPERATOR_POWER_DOWN_CONFIRM ]]; then
    /usr/bin/python3 -c 'import json,sys; sys.path.insert(0,sys.argv[1]); from inspect_teleop_recovery import consume_power_down_receipt; r=json.load(open(sys.argv[2])); consume_power_down_receipt(r["evidence"]["power_down_receipt"]["shutdown_id"])' \
      "$TELEOP_ROOT/scripts" "$report" || { echo 'ERROR: 正常下电记录更新失败，不重新归位。' >&2; return 3; }
  fi
  echo '二次检查通过：本次明确请求重新初始化、归位、对齐；完成前不能遥操。'
}

ensure_host_can() {
  local iface
  if [[ ! -x "$HOST_CAN_SETUP" ]]; then
    echo "ERROR: 主机 CAN 配置程序不存在：$HOST_CAN_SETUP" >&2
    exit 1
  fi
  for iface in can0 can1; do
    if ! ip link show "$iface" 2>/dev/null | grep -q 'state UP'; then
      echo "主机 $iface 未启用，正在配置 CAN FD（可能要求输入 sudo 密码）…"
      "$HOST_CAN_SETUP" "$iface" -fd -b 1000000 -d 5000000
    fi
    ip -brief link show "$iface"
  done
}

ensure_jetson_can() {
  if ssh "$JETSON_HOST" "ip link show '$FOLLOWER_RIGHT_CAN' 2>/dev/null | grep -q 'state UP' && ip link show '$FOLLOWER_LEFT_CAN' 2>/dev/null | grep -q 'state UP'"; then
    ssh "$JETSON_HOST" "ip -brief link show '$FOLLOWER_RIGHT_CAN'; ip -brief link show '$FOLLOWER_LEFT_CAN'"
    return
  fi
  echo "$JETSON_HOST $FOLLOWER_RIGHT_CAN/$FOLLOWER_LEFT_CAN 未启用，正在配置 CAN FD（可能要求输入远端 sudo 密码）…"
  ssh -tt "$JETSON_HOST" "$JETSON_CAN_SETUP $FOLLOWER_RIGHT_CAN -fd -b 1000000 -d 5000000 && $JETSON_CAN_SETUP $FOLLOWER_LEFT_CAN -fd -b 1000000 -d 5000000"
}

ensure_jetson_rgbd_services() {
  if [[ "$TEST_HOST_MODE" == true ]]; then
    ssh "$JETSON_HOST" 'bash /home/openarm/openarm_robot/prepare-host-capture-services.sh'
    return
  fi
  ssh "$JETSON_HOST" 'set -Ee
runtime=/home/nvidia/openarm-rgbd-runtime
root=/home/nvidia/dev/openarm-rgbd-preview
mkdir -p "$runtime"
stage="准备采集服务"
startup_error() {
  echo "ERROR: Jetson $stage 失败（远端脚本第 ${BASH_LINENO[0]} 行）。" >&2
  for log in camera-service record-manager record-bridge; do
    echo "--- $runtime/$log.log ---" >&2
    tail -12 "$runtime/$log.log" >&2 || true
  done
}
trap startup_error ERR
# Serialize double-clicks. Background services must not inherit this lock.
exec 9>"$runtime/startup.lock"
if ! flock -w 15 9; then
  echo "ERROR: 另一窗口正在准备采集服务，请等待其完成后重试。" >&2
  exit 1
fi
# PID files survive reboot, and their numbers can be reused by unrelated
# processes or even desktop threads. Verify the executable and service too.
alive() {
  local pid expected cmd
  test -f "$1" || return 1
  read -r pid <"$1" || return 1
  case "$pid" in ""|*[!0-9]*) return 1 ;; esac
  case "$1" in
    "$runtime/camera-service.pid") expected=jetson_orbbec_rgbd_service.py ;;
    "$runtime/record-manager.pid") expected=jetson_record_manager.py ;;
    *) return 1 ;;
  esac
  test -r "/proc/$pid/cmdline" || return 1
  cmd=$(tr "\000" " " <"/proc/$pid/cmdline") || return 1
  case "$cmd" in
    "/home/nvidia/miniconda3/envs/lerobot/bin/python $root/scripts/$expected "*)
      kill -0 "$pid" 2>/dev/null ;;
    *) return 1 ;;
  esac
}
stage="启动相机服务"
camera_pid=$(pgrep -f "^/home/nvidia/miniconda3/envs/lerobot/bin/python $root/scripts/jetson_orbbec_rgbd_service[.]py( |$)" | head -n1 || true)
if test -n "$camera_pid" && ! test -S /tmp/openarm_rgbd_raw.ipc; then
  echo "相机进程存在但本地采集 IPC 丢失，正在自动重启修复…"
  kill -TERM "$camera_pid" 2>/dev/null || true
  for n in $(seq 1 20); do
    kill -0 "$camera_pid" 2>/dev/null || break
    sleep 0.25
  done
  if kill -0 "$camera_pid" 2>/dev/null; then
    echo "ERROR: 旧相机服务未退出，拒绝启动第二个相机进程。" >&2
    exit 1
  fi
  # Allow Orbbec pipelines to release USB resources before reopening them.
  sleep 12
  camera_pid=""
  rm -f "$runtime/camera-service.pid"
fi
if test -n "$camera_pid"; then
  echo "$camera_pid" >"$runtime/camera-service.pid"
elif ! alive "$runtime/camera-service.pid"; then
  echo "启动 Jetson 三相机服务…"
  nohup bash "$root/scripts/start_jetson_rgbd_service.sh" >"$runtime/camera-service.log" 2>&1 < /dev/null 9>&- & echo $! >"$runtime/camera-service.pid"
fi
stage="启动录制管理服务"
manager_pid=$(pgrep -f "^/home/nvidia/miniconda3/envs/lerobot/bin/python $root/scripts/jetson_record_manager[.]py( |$)" | head -n1 || true)
if test -n "$manager_pid"; then
  echo "$manager_pid" >"$runtime/record-manager.pid"
elif ! alive "$runtime/record-manager.pid"; then
  echo "启动 Jetson 录制管理服务…"
  nohup bash "$root/scripts/start_jetson_record_manager.sh" >"$runtime/record-manager.log" 2>&1 < /dev/null 9>&- & echo $! >"$runtime/record-manager.pid"
fi
# LeRobot state/action recording requires the read-only follower bridge on
# Jetson localhost.  Merely renicing an already-running bridge (the old
# behavior below) leaves every episode unable to start after a Jetson reboot.
stage="准备只读状态桥"
if ! ss -ltn sport = :9000 | grep -q LISTEN; then
  # Keep the first character in brackets so pgrep cannot match this very
  # shell command (its command line contains the search expression).  The
  # former expression matched itself after every Jetson reboot, then wrongly
  # reported a stale robot_bridge process and aborted startup.
  bridge_pid=$(pgrep -f "^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch [r]obot_bridge|[b]ridge_node.*__node:=robot_bridge" | head -n1 || true)
  if test -n "$bridge_pid"; then
    echo "ERROR: robot_bridge 进程存在但 TCP 9000 未监听；为避免影响遥操，不自动杀进程。" >&2
    exit 1
  fi
  echo "启动 Jetson 只读从臂状态/动作桥…"
  nohup bash "$root/scripts/start_jetson_follower_record_bridge.sh" >"$runtime/record-bridge.log" 2>&1 < /dev/null 9>&- & echo $! >"$runtime/record-bridge.pid"
fi
for n in $(seq 1 30); do
  ss -ltn sport = :9000 | grep -q LISTEN && break
  sleep 0.25
done
if ! ss -ltn sport = :9000 | grep -q LISTEN; then
  echo "ERROR: Jetson 只读 robot_bridge 未能监听 127.0.0.1:9000。" >&2
  tail -40 "$runtime/record-bridge.log" >&2 || true
  exit 1
fi
# Enforce the data-plane CPU partition even when services were started by an
# older launcher or a manual command. Camera/recording work must never run on
# CPUs 0-2 reserved for follower safety and CAN control.
for pid_file in "$runtime/camera-service.pid" "$runtime/record-manager.pid"; do
  if alive "$pid_file"; then
    taskset --all-tasks --pid --cpu-list 3-7 "$(cat "$pid_file")" >/dev/null
  fi
done
bridge_pids=$(pgrep -f "^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch robot_bridge|^/usr/bin/python3 /home/nvidia/dev/openarm-rgbd-preview/ros2_robot/install/robot_bridge/.*/bridge_node" || true)
for bridge_pid in $bridge_pids; do
  taskset --all-tasks --pid --cpu-list 3-7 "$bridge_pid" >/dev/null 2>&1 || true
  renice -n 2 -p "$bridge_pid" >/dev/null 2>&1 || true
done
stage="等待相机采集接口"
for n in $(seq 1 20); do
  test -S /tmp/openarm_rgbd_raw.ipc && break
  sleep 1
done
if ! test -S /tmp/openarm_rgbd_raw.ipc; then
  echo "ERROR: Jetson 相机服务未就绪：20 秒内未创建采集 IPC。相机日志如下：" >&2
  tail -40 "$runtime/camera-service.log" >&2 || true
  exit 1
fi
stage="核验录制服务与三路相机健康状态"
/home/nvidia/miniconda3/envs/lerobot/bin/python - <<PY
import json, time, zmq
context = zmq.Context()
deadline = time.monotonic() + 20
reason = "录制服务尚未响应"
try:
    while time.monotonic() < deadline:
        client = context.socket(zmq.REQ)
        client.setsockopt(zmq.LINGER, 0)
        client.setsockopt(zmq.SNDTIMEO, 1000)
        client.setsockopt(zmq.RCVTIMEO, 1000)
        try:
            client.connect("tcp://127.0.0.1:5557")
            client.send_json({"command": "status"})
            result = client.recv_json()
            if not isinstance(result, dict):
                reason = "录制服务返回了无效状态"
            elif result.get("ok") is not True:
                reason = "录制服务未就绪：" + str(result.get("error"))
            else:
                health = result.get("camera_health")
                if isinstance(health, dict) and health.get("ok") is True:
                    print("✓ Jetson 录制服务可响应，三路相机健康检查通过")
                    break
                reason = "相机健康检查未通过：" + json.dumps(health, ensure_ascii=False)
        except (zmq.ZMQError, ValueError) as exc:
            reason = "录制服务状态查询失败：" + str(exc)
        finally:
            client.close(0)
        time.sleep(0.5)
    else:
        raise SystemExit("ERROR: " + reason)
finally:
    context.term()
PY'
}

stop_recording_on_exit() {
  # Closing the preview window must not leave a hidden recording running.
  ssh "$JETSON_HOST" "$RECORDER_PYTHON -" <<'PY' || true
import zmq
c=zmq.Context(); s=c.socket(zmq.REQ); s.setsockopt(zmq.LINGER, 0); s.setsockopt(zmq.SNDTIMEO, 2000); s.setsockopt(zmq.RCVTIMEO, 2000); s.connect("tcp://127.0.0.1:5557")
s.send_json({"command":"status"}); status=s.recv_json()
if status.get("running"):
    s.close(0); c.term(); c=zmq.Context(); s=c.socket(zmq.REQ); s.setsockopt(zmq.LINGER, 0); s.setsockopt(zmq.SNDTIMEO, 2000); s.setsockopt(zmq.RCVTIMEO, 2000); s.connect("tcp://127.0.0.1:5557"); s.send_json({"command":"stop"}); print(s.recv_json())
PY
}

ensure_recording_idle() {
  # A previous UI crash must not make a newly opened window look as if it
  # started recording by itself.  Finish any orphaned recorder first.
  ssh "$JETSON_HOST" "$RECORDER_PYTHON -" <<'PY'
import time, zmq
endpoint = "tcp://127.0.0.1:5557"
def request(command):
    context = zmq.Context(); socket = context.socket(zmq.REQ)
    socket.setsockopt(zmq.LINGER, 0); socket.setsockopt(zmq.SNDTIMEO, 3000); socket.setsockopt(zmq.RCVTIMEO, 3000)
    socket.connect(endpoint); socket.send_json({"command": command})
    response = socket.recv_json(); socket.close(0); context.term(); return response
status = request("status")
if status.get("phase") == "awaiting_result" and status.get("recording_active") is False:
    print("上次录制已中断，原条目等待你选择成功或失败并保存；即将打开该条目，不自动跳号。")
    raise SystemExit(0)
if status.get("running"):
    print("发现上次遗留录制，正在停止并保存：" + str(status.get("dataset_root")))
    request("stop")
    for _ in range(12):
        time.sleep(1); status = request("status")
        if status.get("phase") == "awaiting_result" and status.get("recording_active") is False:
            print("录制已停止，条目保留等待你确认保存；即将打开原条目。")
            raise SystemExit(0)
        if not status.get("running"):
            break
if status.get("running"):
    raise SystemExit("ERROR: 遗留录制未能停止，请查看 Jetson 录制日志")
print("录制状态：未录制（等待界面按钮）")
PY
}

ensure_teleop_service() {
  [[ -f "$TELEOP_SERVICE_SOURCE" ]] || {
    echo "ERROR: 遥操服务模板不存在：$TELEOP_SERVICE_SOURCE" >&2
    exit 1
  }
  if ! cmp -s "$TELEOP_SERVICE_SOURCE" "$TELEOP_SERVICE_DEST"; then
    install -Dm644 "$TELEOP_SERVICE_SOURCE" "$TELEOP_SERVICE_DEST"
    systemctl --user daemon-reload
  fi
}

if [[ "$(basename "$COLLECTION_CONSOLE")" == mushroom_collection_console.py ]]; then
  # Opening the operator console must never imply permission to enable/home.
  # Keep recorder/session state intact; the console owns explicit save/stop.
  # CAN belongs to the explicit START preflight. STOP must remain accessible
  # with either adapter unplugged or the Jetson offline.
  ensure_teleop_service
  if ssh -o BatchMode=yes "$JETSON_HOST" true; then
    ensure_jetson_rgbd_services || echo '采集服务未就绪，仍可打开控制台检查或停止遥操。' >&2
  else
    echo 'Jetson 未连接，仍可打开控制台并停止本机遥操。' >&2
  fi
  profile=jetson
  [[ "$TEST_HOST_MODE" != true ]] || profile=host-test
  export OPENARM_TELEOP_PROFILE="$profile"
  echo '采集界面即将打开；不会启动或重启遥操。请在界面点击“开始主从遥操…”。'
  extra_args=()
  if [[ -n "${COLLECTION_CONSOLE_EXTRA_ARGS//[[:space:]]/}" ]]; then
    read -r -a extra_args <<<"$COLLECTION_CONSOLE_EXTRA_ARGS"
  fi
  # The initializer no longer owns the lifecycle while the window is open.
  flock -u 9
  exec 9>&-
  exec "$COLLECTION_PYTHON" "$COLLECTION_CONSOLE" --jetson "$PEER_IP" \
    --jetson-ssh "$JETSON_HOST" --teleop-profile "$profile" \
    --preview-port 5556 --record-port 5557 "${extra_args[@]}"
fi

say "1/5 检查主机 CAN 与网络"
echo "  机械臂可能运动：否（本步骤只检查主机 CAN、网线、IP 和 SSH）"
echo "  现在可以遥操：否"
echo "  你现在应当：保持机械臂静止，等待检查完成"
ensure_host_can
ping -c 2 -W 1 "$PEER_IP" || { echo 'ERROR: 有线网络不可达；本次不启动、不恢复运动。检查网线、Jetson电源与192.0.2.2。' >&2; exit 2; }
ssh -o ConnectTimeout=8 "$JETSON_HOST" 'hostname; uptime -p' || { echo 'ERROR: SSH连接失败；网络连通不等于Jetson服务就绪，本次不恢复运动。' >&2; exit 2; }
say "2/5 检查 Jetson 从臂 CAN 与 RGB-D 服务"
echo "  机械臂可能运动：否（本步骤只检查 CAN、相机和录制服务）"
echo "  现在可以遥操：否"
echo "  你现在应当：保持从臂周围无人和无障碍物"
ensure_jetson_can
ensure_jetson_rgbd_services
[[ -f "$TELEOP_CORE" ]] || { echo "ERROR: 遥操核心脚本不存在：$TELEOP_CORE" >&2; exit 1; }
echo "使用与“启动主从遥操”完全相同的遥操核心：$TELEOP_CORE"
# Run teleoperation as a permanent user service rather than a transient unit.
# A stopped transient unit remains registered briefly; recreating it under the
# same name used to fail after a second desktop click, leaving the follower in
# FAULT.  A regular unit has atomic, repeatable restart semantics.
ensure_teleop_service
status="$(teleop_status)"
motor_report="$(/usr/bin/python3 "$TELEOP_ROOT/scripts/check_motor_enable.py" --jetson "$JETSON_HOST" --follower-interfaces "$FOLLOWER_RIGHT_CAN" "$FOLLOWER_LEFT_CAN")" || true
motors_enabled=false
recover_power_cycle=false
if /usr/bin/python3 -c 'import json,sys; sys.exit(json.load(sys.stdin).get("result") != "ENABLED")' <<<"$motor_report"; then
  motors_enabled=true
elif /usr/bin/python3 "$TELEOP_ROOT/scripts/check_power_cycle_recovery.py" <<<"[$status,$motor_report]"; then
  echo '检测到旧控制栈仍为 RUNNING，但主从 32 个电机均未使能（可能刚断电重上电）。'
  echo '不能复用旧状态；本次将重新初始化、归位、对齐，完成前不能遥操。'
  echo '请确认电源稳定、急停已按正常流程解除、四臂路径安全且无夹持物。'
  # A stale RUNNING may follow power loss while holding an object. Never
  # treat opening the preview as permission to move four arms after a fault.
  echo '确认无夹持物、四臂路径清空、有人守急停后输入 r 或“恢复”并回车；其他输入取消。'
  confirmation=''
  if ! read -r -t 60 confirmation </dev/tty; then
    echo '未收到恢复确认，不重新使能或归位。' >&2; exit 2
  fi
  case "$confirmation" in r|R|恢复) ;; *) echo '已取消恢复，不驱动机械臂。'; exit 2 ;; esac
  # A separate recorder may still be saving even if the control lock is clear.
  if ! ssh "$JETSON_HOST" "$RECORDER_PYTHON -" <<'PY'
import zmq
context = zmq.Context()
socket = context.socket(zmq.REQ)
socket.setsockopt(zmq.LINGER, 0)
socket.setsockopt(zmq.SNDTIMEO, 3000)
socket.setsockopt(zmq.RCVTIMEO, 3000)
socket.connect("tcp://127.0.0.1:5557")
try:
    socket.send_json({"command": "status"})
    reply = socket.recv_json()
    if reply.get("ok") is not True or reply.get("running") is not False:
        raise RuntimeError("录制器未确认空闲，请先停止并保存")
finally:
    socket.close(0)
    context.term()
PY
  then
    echo 'ERROR: 未确认录制空闲，不重新归位。' >&2
    exit 2
  fi
  # Recheck after the countdown and recorder query; never use stale approval.
  status="$(teleop_status)"
  motor_report="$(/usr/bin/python3 "$TELEOP_ROOT/scripts/check_motor_enable.py" --jetson "$JETSON_HOST" --follower-interfaces "$FOLLOWER_RIGHT_CAN" "$FOLLOWER_LEFT_CAN")" || true
  if ! /usr/bin/python3 "$TELEOP_ROOT/scripts/check_power_cycle_recovery.py" <<<"[$status,$motor_report]"; then
    echo 'ERROR: 确认期间状态发生变化，本次不重新归位。' >&2
    exit 2
  fi
  recover_power_cycle=true
fi
if [[ "$recover_power_cycle" != true ]] && {
   [[ "$motors_enabled" != true ]] || ! status_is_safe_to_reuse "$status"; } && {
   systemctl --user is-active --quiet "$TELEOP_SERVICE" ||
   [[ -f "$HOME/.local/state/openarm/last-power-down.json" ]]; }; then
  if recover_restarted_peer; then
    recover_power_cycle=true
  else
    recovery_result=$?
    if [[ "$recovery_result" == 2 || "$recovery_result" == 3 ]]; then
      echo '现在不能遥操。如需重试，请重新打开桌面启动器，在恢复提示处确认；末尾“按 Enter 关闭”不能恢复启动。'
      exit 2
    fi
  fi
fi
if [[ "$recover_power_cycle" != true && "$motors_enabled" == true ]] && refresh_healthy_running_status; then
  say "3/5 复用已经运行的双臂遥操"
  echo "  机械臂可能运动：是；现有主从跟随保持不变，不重新归零"
  echo "  现在可以遥操：仅处于 FOLLOW 的手臂；HOLD/回位状态保持不变"
  echo "  遥操状态：RUNNING；重复打开采集界面不会中断现有控制。"
elif [[ "$recover_power_cycle" != true ]] && {
     systemctl --user is-active --quiet "$TELEOP_SERVICE" ||
     grep -Eq '"state": "(RUNNING|FAULT|E_STOP)"' <<<"$status"; }; then
  echo 'ERROR: 已有控制栈但健康检查未通过。本次只退出启动，不自动重启或归零。' >&2
  status_is_safe_to_reuse "$status" --explain || true
  echo '若提示历史健康锁定，排除异常并清空四臂路径后，重新打开启动器，按恢复提示确认。' >&2
  echo '真实电机故障、未知反馈、HOLD/回位或录制中不会自动重启。' >&2
  echo "$status" >&2
  echo "电机真实使能检查：$motor_report" >&2
  exit 2
else
  say "3/5 启动受控双臂遥操"
  echo "  机械臂可能运动：是；主从左右臂将依次自动回到初始位"
  echo "  现在可以遥操：否"
  echo "  你现在应当：不要触碰机械臂，无需按键，等待终端显示 RUNNING"
  : >"$LOG_DIR/teleop.log"
  systemctl --user restart "$TELEOP_SERVICE"
  teleop_pid="$(systemctl --user show "$TELEOP_SERVICE" --property=MainPID --value)"
  progress_count=0
  # The core has separate bounded follower-homing, leader-homing and ALIGN
  # phases.  Its legitimate cold-start budget is longer than 60 seconds; the
  # old outer timeout could abandon a healthy launch while stage 5/6 was still
  # progressing.  Keep polling the service, but never declare RUNNING early.
  for n in $(seq 1 140); do
    status=$(teleop_status)
    mapfile -t progress_lines < <(grep -E '^\[[0-6]/6\]' "$LOG_DIR/teleop.log" 2>/dev/null || true)
    while (( progress_count < ${#progress_lines[@]} )); do
      echo "  遥操启动进度：${progress_lines[$progress_count]}"
      progress_count=$((progress_count + 1))
    done
    # Never accept a stale RUNNING snapshot from the stack being replaced.
    # The current service instance must first print its own completion marker,
    # then the authoritative follower state must satisfy every follow gate.
    if grep -q '^启动完成：状态 RUNNING' "$LOG_DIR/teleop.log" 2>/dev/null &&
       status_is_healthy_running "$status"; then
      break
    fi
    if ! systemctl --user is-active --quiet "$TELEOP_SERVICE"; then
      echo "ERROR: 遥操启动脚本已退出，未进入 RUNNING。最后日志如下：" >&2
      tail -n 30 "$LOG_DIR/teleop.log" >&2 || true
      exit 2
    fi
    sleep 1
  done
  if ! grep -q '^启动完成：状态 RUNNING' "$LOG_DIR/teleop.log" 2>/dev/null ||
     ! status_is_healthy_running "${status:-}"; then
    echo "ERROR: 本次启动未在 140 秒内完成全部跟随准入条件。查看 $LOG_DIR/teleop.log" >&2
    exit 1
  fi
fi
echo '  正在核实本会话两端全部 32 个电机的持续健康检查…'
physical_ready=false
for attempt in $(seq 1 12); do
  status="$(teleop_status)"
  if /usr/bin/python3 "$TELEOP_ROOT/scripts/check_remote_running_status.py" \
      --health-report /tmp/openarm-remote-teleop/live-health.json <<<"$status"; then
    physical_ready=true; break
  fi
  sleep 0.5
done
if [[ "$physical_ready" != true ]]; then
  echo 'ERROR: 电机健康检查未通过；即使软件显示 RUNNING，也不能宣布可遥操。本次不自动重启。' >&2
  /usr/bin/python3 "$TELEOP_ROOT/scripts/check_remote_running_status.py" --explain \
    --health-report /tmp/openarm-remote-teleop/live-health.json <<<"$status" || true
  exit 2
fi
echo "  机械臂可能运动：是；各臂按 FOLLOW/HOLD/回位模式运行"
echo "  现在可以遥操：仅 FOLLOW 手臂；请查看界面的左右臂模式"
echo "  遥操控制栈：RUNNING（不代表处于 HOLD 的手臂也会跟随）。"
say "4/5 准备 Jetson 本地 RGB-D 采集"
echo "  机械臂可能运动：是（遥操继续运行，本步骤不会额外驱动机械臂）"
echo "  现在可以遥操：仅 FOLLOW 手臂；HOLD 手臂保持不动"
echo "  你现在应当：等待确认录制状态；此时不会自动开始录制"
ensure_recording_idle
trap stop_recording_on_exit EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
say "5/5 打开主机实时预览"
echo "  机械臂可能运动：是（遥操继续运行）"
echo "  现在可以遥操：仅 FOLLOW 手臂；HOLD 手臂保持不动"
echo "当前只打开实时预览和正式采集会话界面，不会自动录制。"
echo "选择任务后点击“开始本 episode”；结束时明确选择成功、失败或中止。"
echo "停止录制只停止数据保存，不会停止机械臂遥操。"
echo "若窗口意外关闭，会安全结束当前 episode，但绝不会停止机械臂遥操。"
echo "相机预览和本地录制独立运行；遥操故障不会再关闭采图窗口。"
[[ -f "$COLLECTION_CONSOLE" ]] || { echo "ERROR: 采集界面不存在：$COLLECTION_CONSOLE" >&2; exit 1; }
collection_console_extra_args=()
if [[ -n "${COLLECTION_CONSOLE_EXTRA_ARGS//[[:space:]]/}" ]]; then
  read -r -a collection_console_extra_args <<<"$COLLECTION_CONSOLE_EXTRA_ARGS"
fi
QT_QPA_FONTDIR=/usr/share/fonts/truetype/dejavu \
  "$COLLECTION_PYTHON" "$COLLECTION_CONSOLE" \
    --jetson "$PEER_IP" --preview-port 5556 --record-port 5557 \
    "${collection_console_extra_args[@]}" \
    2> >(grep -v -E '^(QFontDatabase: Cannot find font directory|Note that Qt no longer ships fonts)' >&2)
