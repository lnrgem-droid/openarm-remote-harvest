#!/usr/bin/python3
"""Right follower J7 (DM-J4340-2EC) zero tool.  Claude, 2026-12-21.

Hand-guided method.  The motor stays DISABLED the whole time; a person turns
the wrist by hand while this tool reads the output-shaft encoder.

Frames this tool can send (nothing else, never to another motor):
  0x7FF  07 00 CC 00 00 00 00 00   status refresh            (read-only)
  0x7FF  07 00 33 RID 00 00 00 00  register read             (read-only)
  0x007  FF FF FF FF FF FF FF FE   save position zero        (setzero only, once,
                                                               after typed confirmation)
`sniff` sends nothing at all.

Commands
  check            host / adapter / idle checks, can1 state (sends nothing)
  regs             read J7 registers and compare with the 12-20 readback
  watch            live J7 angle (writes /tmp/j7_live.txt for `view`); Ctrl-C stops
  view             show /tmp/j7_live.txt (no CAN access; for a second terminal)
  mark NAME        average 2 s while still; NAME = pos_stop | neg_stop | visual_zero
  plan             zero target = pos_stop - 90 deg, with consistency checks
  setzero          write the zero once (needs plan, stillness, |error| <= tol, typed ZERO)
  verify           read the angle (after setzero / after a power cycle)
  sniff [SECONDS]  passive decode of all right-arm motors while teleop runs
"""
import datetime
import json
import math
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

IFACE = "can1"
TX_ID, RX_ID = 0x07, 0x17
PMAX, VMAX, TMAX = 12.5, 20.0, 28.0            # J7 registers read back 12-20
STATE_DIR = Path.home() / "claude_changes_20261219" / "j7_zero"
STATE = STATE_DIR / "state.json"
LOG = STATE_DIR / "j7_zero.log"
LIVE = Path("/tmp/j7_live.txt")
LIVE_JSON = Path("/tmp/j7_live.json")
MUTEX = "\0claude-right-j7-zero-tool"
STOP_DEG = 90.0                                 # OpenArm: positive J7 stop = +90 deg
VISUAL_TOL_DEG = 6.0
WIRE = struct.Struct("=IBBBB64s")               # struct canfd_frame
CANFD_BRS = 0x01
SO_TIMESTAMPNS = 35

# register id -> expected raw uint32 (junior's 12-20 21:54 readback of this motor)
REG_REF = {7: 0x17, 8: 0x07, 9: 0, 10: 1, 20: 0x42200000, 21: 0x41480000,
           22: 0x41A00000, 23: 0x41E00000, 35: 9}
REG_NAME = {7: "MST_ID", 8: "ESC_ID", 9: "TIMEOUT", 10: "CTRL_MODE(1=MIT)", 20: "Gr",
            21: "PMAX", 22: "VMAX", 23: "TMAX", 35: "can_br(9=5M)"}
FLOAT_REGS = {20, 21, 22, 23}

# per-motor wire ranges for `sniff` (motor-side registers, not the compiled table)
SNIFF = {0x11: ("J1", 45, 54), 0x12: ("J2", 45, 54), 0x13: ("J3", 20, 28), 0x14: ("J4", 20, 28),
         0x15: ("J5", 50, 10), 0x16: ("J6", 50, 10), 0x17: ("J7", 20, 28), 0x18: ("G", 50, 10)}

BUSY = (b"openarm_gravity_pd", b"remote-teleop", b"bimanual_follow", b"left_only_follow",
        b"ros2_control_node", b"openarm-can-", b"cansend", b"cangen", b"preflight_motor_feedback",
        b"j7_auto_zero")


def now():
    return datetime.datetime.now().astimezone().isoformat(timespec="milliseconds")


def log(*a):
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    line = " ".join(str(x) for x in a)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(f"{now()} {line}\n")


def die(msg):
    print(f"停止：{msg}", flush=True)
    log("ABORT", msg)
    sys.exit(2)


def load_state():
    try:
        return json.loads(STATE.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}


def save_state(st):
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    tmp = STATE.with_suffix(".tmp")
    tmp.write_text(json.dumps(st, indent=1, ensure_ascii=False), encoding="utf-8")
    os.replace(tmp, STATE)


def u2f(x, lim, bits):
    return x * (2.0 * lim) / ((1 << bits) - 1) - lim


def decode(b, vmax=VMAX, tmax=TMAX):
    raw_q = (b[1] << 8) | b[2]
    return {"id": b[0] & 0x0F, "err": b[0] >> 4, "raw": raw_q,
            "q": u2f(raw_q, PMAX, 16), "v": u2f((b[3] << 4) | (b[4] >> 4), vmax, 12),
            "t": u2f(((b[4] & 0x0F) << 8) | b[5], tmax, 12), "tmos": b[6], "trot": b[7]}


def deg(r):
    return r * 180.0 / math.pi


# ---------------------------------------------------------------- host / bus
def link_info():
    d, = json.loads(subprocess.check_output(["/usr/sbin/ip", "-j", "-s", "-d", "link", "show",
                                             "dev", IFACE], timeout=3))
    return d, d["linkinfo"]["info_data"]


def host_checks():
    node = os.uname().nodename
    if os.uname().machine != "aarch64" or node != "nvidia-desktop":
        die(f"不是现场 Jetson（{node}）")
    dev = (Path("/sys/class/net") / IFACE / "device").resolve(strict=True)
    vid = (dev.parent / "idVendor").read_text().strip()
    pid = (dev.parent / "idProduct").read_text().strip()
    if (vid, pid) != ("0c72", "0011"):
        die(f"{IFACE} 不在机械臂 CAN 盒上（{vid}:{pid}）")
    return dev.name


def busy_processes():
    found = []
    me = os.getpid()
    for p in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            if int(p.parent.name) == me:
                continue
            args = p.read_bytes().lower()
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if b"j7_zero_tool" in args:
            continue
        for k in BUSY:
            if k in args:
                found.append((p.parent.name, args.replace(b"\0", b" ")[:120].decode(errors="replace")))
                break
    for key in ("openarm_remote_runtime.sock", "openarm_follower_watchdog.sock"):
        if (Path("/tmp") / key).exists():
            found.append(("-", f"/tmp/{key} exists"))
    return found


def ip(*args):
    subprocess.run(["/usr/bin/sudo", "-n", "/usr/sbin/ip", "link", "set", "dev", IFACE, *args],
                   check=True, timeout=5)


def _interrupt(*_):
    raise KeyboardInterrupt()


class Bus:
    """Brings can1 up (CAN FD 1M/5M) if it is down and restores it afterwards."""

    def __init__(self, need_idle=True):
        self.mutex = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            self.mutex.bind(MUTEX)
        except OSError:
            die("另一个 j7_zero_tool（例如 watch）正在占用 CAN，先停掉它")
        host_checks()
        if need_idle:
            b = busy_processes()
            if b:
                die("遥操作/控制程序或其他发送程序在运行：" + "; ".join(f"{p} {c}" for p, c in b))
        d, i = link_info()
        self.was_up = "UP" in d["flags"]
        if self.was_up:
            if not ("FD" in i.get("ctrlmode", []) and i["bittiming"]["bitrate"] == 1000000
                    and i.get("data_bittiming", {}).get("bitrate") == 5000000):
                die(f"{IFACE} 已启用但不是 CAN FD 1M/5M，不改动")
        else:
            ip("type", "can", "bitrate", "1000000", "dbitrate", "5000000", "fd", "on")
            ip("up")
            log("BUS up by tool")
        self.s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        self.s.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        self.s.bind((IFACE,))
        self.s.setblocking(False)
        for sig in (signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, _interrupt)

    def close(self):
        try:
            self.s.close()
        finally:
            if not self.was_up:
                try:
                    ip("down")
                finally:
                    ip("type", "can", "bitrate", "1000000", "fd", "off")
                log("BUS restored down")

    def drain(self):
        while select.select([self.s], [], [], 0)[0]:
            self.s.recv(72)

    def send(self, can_id, data):
        assert len(data) == 8
        pkt = WIRE.pack(can_id, 8, CANFD_BRS, 0, 0, bytes(data))
        if self.s.send(pkt) != 72:
            die("CAN 发送不完整")

    def reply(self, timeout=0.08, want=None):
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0 or not select.select([self.s], [], [], left)[0]:
                return None
            pkt = self.s.recv(72)
            cid, n, _, _, _, buf = WIRE.unpack(pkt)
            if cid & 0x1FFFFFFF == RX_ID and n == 8 and (want is None or want(buf[:8])):
                return bytes(buf[:8])

    def status(self):
        self.drain()
        self.send(0x7FF, [TX_ID, 0x00, 0xCC, 0, 0, 0, 0, 0])
        b = self.reply(want=lambda x: (x[0] & 0x0F) == TX_ID)
        return decode(b) if b else None

    def reg(self, rid):
        self.drain()
        self.send(0x7FF, [TX_ID, 0x00, 0x33, rid, 0, 0, 0, 0])
        b = self.reply(want=lambda x: x[0] == TX_ID and x[1] == 0 and x[2] == 0x33 and x[3] == rid)
        return int.from_bytes(b[4:8], "little") if b else None


def sample(bus, seconds, hz=20):
    out = []
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        r = bus.status()
        if r is None:
            die("J7 没有回应（检查电源和 CAN 线）")
        if r["err"] != 0:
            die(f"J7 状态码 {r['err']:#x}（0 = 失能才允许继续）")
        out.append(r)
        time.sleep(1.0 / hz)
    return out


def still(rs, spread_deg=0.10):
    qs = [deg(r["q"]) for r in rs]
    return max(qs) - min(qs) <= spread_deg and max(abs(r["v"]) for r in rs) < 0.05, sum(qs) / len(qs), max(qs) - min(qs)


# ---------------------------------------------------------------- commands
def cmd_check():
    port = host_checks()
    d, i = link_info()
    print(f"主机 OK，{IFACE} 在 USB 口 {port}，状态 {d['operstate']} {i.get('state')} mtu {d['mtu']} "
          f"ctrlmode {i.get('ctrlmode', [])}")
    b = busy_processes()
    print("控制/发送程序：" + ("无" if not b else "; ".join(f"{p} {c}" for p, c in b)))
    rl = [ln for p in Path("/proc/net/can").glob("rcvlist_*") for ln in p.read_text().splitlines()
          if IFACE in ln]
    print(f"{IFACE} 上的其他接收者：{len(rl)} 条")
    st = load_state()
    print("已存记录：" + (json.dumps(st, ensure_ascii=False) if st else "无"))


def cmd_regs():
    bus = Bus()
    try:
        bad = 0
        for rid, ref in REG_REF.items():
            v = bus.reg(rid)
            if v is None:
                print(f"RID {rid:2d} {REG_NAME[rid]:16s} 无回应"); bad += 1; continue
            show = struct.unpack("<f", v.to_bytes(4, "little"))[0] if rid in FLOAT_REGS else v
            ok = v == ref
            bad += not ok
            print(f"RID {rid:2d} {REG_NAME[rid]:16s} {show:<12g} {'OK' if ok else '不一致!'}")
        log("REGS bad", bad)
        print("寄存器全部一致" if not bad else f"{bad} 项不一致：先停下")
    finally:
        bus.close()


def live_line(r, st):
    q = deg(r["q"])
    s = f"J7 = {q:+9.3f} deg   速度 {r['v']:+.3f} rad/s   力矩 {r['t']:+.2f} N*m   线圈 {r['trot']} C   状态 {r['err']}"
    tgt = st.get("plan", {}).get("target_raw_deg")
    if tgt is not None and not st.get("zero", {}).get("written"):
        dlt = tgt - q
        hint = "到位，别动" if abs(dlt) <= st.get("plan", {}).get("tol_deg", 0.3) else \
            ("往读数增大的方向转" if dlt > 0 else "往读数减小的方向转")
        s += f"\n距零点目标 {dlt:+8.3f} deg   -> {hint}"
    return s


def cmd_watch():
    bus = Bus()
    st = load_state()
    try:
        print("Ctrl-C 结束。另一台终端可运行  python3 j7_zero_tool.py view")
        k = 0
        while True:
            r = bus.status()
            if r is None:
                line = "J7 没有回应"
            else:
                line = live_line(r, st)
            LIVE.write_text(f"{datetime.datetime.now():%H:%M:%S.%f}\n{line}\n", encoding="utf-8")
            tmpj = LIVE_JSON.with_suffix(".tmp")
            tmpj.write_text(json.dumps({"mono": time.monotonic(), "r": r}), encoding="utf-8")
            os.replace(tmpj, LIVE_JSON)
            if k % 5 == 0:
                print(line.replace("\n", "  |  "), flush=True)
            k += 1
            if k % 20 == 0:
                st = load_state()
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        bus.close()


def cmd_view():
    try:
        while True:
            txt = LIVE.read_text(encoding="utf-8") if LIVE.exists() else "（还没有数据：watch 没在运行）"
            sys.stdout.write("\033[2J\033[H" + txt)
            sys.stdout.flush()
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass


def watch_running():
    m = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        m.bind(MUTEX)
        return False
    except OSError:
        return True
    finally:
        m.close()


def sample_live(seconds):
    """Read the running `watch` (10 Hz) instead of the bus."""
    out, seen = [], set()
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        try:
            d = json.loads(LIVE_JSON.read_text(encoding="utf-8"))
        except (FileNotFoundError, ValueError):
            d = None
        if d and d["r"] and time.monotonic() - d["mono"] < 0.5 and d["mono"] not in seen:
            seen.add(d["mono"])
            if d["r"]["err"] != 0:
                die(f"J7 状态码 {d['r']['err']:#x}（0 = 失能才允许继续）")
            out.append(d["r"])
        time.sleep(0.05)
    if len(out) < seconds * 5:
        die("watch 的实时数据不新鲜（watch 还在运行吗？）")
    return out


def cmd_mark(name):
    if name not in ("pos_stop", "neg_stop", "visual_zero"):
        die("NAME 只能是 pos_stop / neg_stop / visual_zero")
    if watch_running():
        rs = sample_live(2.0)
    else:
        bus = Bus()
        try:
            rs = sample(bus, 2.0)
        finally:
            bus.close()
    ok, mean, spread = still(rs)
    if not ok:
        die(f"2 秒内不稳定（抖动 {spread:.3f} deg），请扶稳后重来")
    st = load_state()
    st.setdefault("marks", {})[name] = {"deg": round(mean, 4), "spread_deg": round(spread, 4),
                                        "torque_nm": round(sum(r["t"] for r in rs) / len(rs), 3),
                                        "time": now()}
    st.pop("plan", None)
    save_state(st)
    log("MARK", name, mean, spread)
    print(f"已记录 {name} = {mean:+.3f} deg（抖动 {spread:.3f}）")


def cmd_plan(tol=0.3):
    st = load_state()
    m = st.get("marks", {})
    if "pos_stop" not in m:
        die("还没有 pos_stop")
    tgt = m["pos_stop"]["deg"] - STOP_DEG
    notes = []
    ok = True
    if "visual_zero" in m:
        dv = m["visual_zero"]["deg"] - tgt
        notes.append(f"目测零姿与止挡推算差 {dv:+.2f} deg")
        if abs(dv) > VISUAL_TOL_DEG:
            ok = False
            notes.append(f"超过 {VISUAL_TOL_DEG} deg：止挡可能找错（或方向反了），不要写零")
    else:
        notes.append("没有目测零姿记录（建议补 mark visual_zero）")
    if "neg_stop" in m:
        span = m["pos_stop"]["deg"] - m["neg_stop"]["deg"]
        mid = (m["pos_stop"]["deg"] + m["neg_stop"]["deg"]) / 2
        notes.append(f"两止挡间距 {span:.2f} deg（标称 180），中点 {mid:+.3f}，与正向推算差 {mid - tgt:+.2f} deg")
        if span < 0:
            ok = False
            notes.append("正向止挡读数小于负向：方向和预期相反，停下核对")
    if abs(tgt) > 170:
        notes.append("目标接近 ±180 deg，留意编码器跨界")
    st["plan"] = {"target_raw_deg": round(tgt, 4), "tol_deg": tol, "consistent": ok, "time": now()}
    save_state(st)
    log("PLAN", tgt, ok, notes)
    print(f"零点目标（当前编码器读数）= {tgt:+.3f} deg   = 正向止挡 {m['pos_stop']['deg']:+.3f} - 90")
    for n in notes:
        print(" - " + n)
    print("可以写零" if ok else "不满足条件，先别写零")


def cmd_setzero(force=False):
    st = load_state()
    p = st.get("plan")
    if not p:
        die("先运行 plan")
    if st.get("zero", {}).get("written"):
        die("零点已经写过一次；如需重写，先和 Claude 确认")
    if not p["consistent"] and not force:
        die("plan 不一致，拒绝写零")
    bus = Bus()
    try:
        for rid in (7, 8, 9, 10, 21, 22, 23):
            if bus.reg(rid) != REG_REF[rid]:
                die(f"寄存器 RID {rid} 和留档不一致")
        rs = sample(bus, 1.0)
        ok, mean, spread = still(rs, 0.05)
        if not ok:
            die(f"不够稳（抖动 {spread:.3f} deg）")
        err = mean - p["target_raw_deg"]
        if abs(err) > p["tol_deg"]:
            die(f"离目标 {err:+.3f} deg，超过 {p['tol_deg']} deg")
        print(f"当前 {mean:+.3f} deg，目标 {p['target_raw_deg']:+.3f}，误差 {err:+.3f} deg，失能，稳定。")
        print("输入 ZERO 回车后写零（其他输入取消）：", flush=True)
        if sys.stdin.readline().strip() != "ZERO":
            die("已取消")
        before = bus.status()
        log("SETZERO before", before)
        bus.drain()
        bus.send(TX_ID, [0xFF] * 7 + [0xFE])
        log("SETZERO sent 007 FFFFFFFFFFFFFFFE")
        time.sleep(0.1)
        after = sample(bus, 1.0)
        ok2, mean2, spread2 = still(after, 0.05)
        log("SETZERO after", mean2, spread2)
        st["zero"] = {"written": True, "time": now(), "raw_before_deg": round(mean, 4),
                      "err_to_target_deg": round(err, 4), "reading_after_deg": round(mean2, 4)}
        save_state(st)
        if abs(mean2) <= 0.05:
            print(f"写零完成：现在读数 {mean2:+.3f} deg。下一步：断电重启电机后运行 verify。")
        else:
            print(f"写零后读数 {mean2:+.3f} deg，不是 0，先停下，不要重发。")
    finally:
        bus.close()


def cmd_verify():
    bus = Bus()
    try:
        rs = sample(bus, 1.0)
    finally:
        bus.close()
    ok, mean, spread = still(rs, 0.2)
    st = load_state()
    st.setdefault("verify", []).append({"time": now(), "deg": round(mean, 4), "still": ok})
    save_state(st)
    log("VERIFY", mean, spread)
    print(f"J7 = {mean:+.3f} deg（抖动 {spread:.3f}），状态 {rs[-1]['err']}，线圈 {rs[-1]['trot']} C")
    if st.get("zero", {}).get("written"):
        print("没动过手腕时应接近写零后的读数 0；目视：输出连接片应沿前臂中线指向夹爪。")


def cmd_sniff(seconds=30.0):
    host_checks()
    d, i = link_info()
    if "UP" not in d["flags"]:
        die(f"{IFACE} 没启用（遥操作没运行），没东西可听")
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
    s.bind((IFACE,))
    last = {}
    t0 = time.monotonic()
    t_print = t0
    try:
        while time.monotonic() - t0 < seconds:
            if select.select([s], [], [], 0.2)[0]:
                cid, n, _, _, _, buf = WIRE.unpack(s.recv(72))
                cid &= 0x1FFFFFFF
                if cid in SNIFF and n == 8:
                    name, vm, tm = SNIFF[cid]
                    last[name] = decode(buf[:8], vm, tm)
            if time.monotonic() - t_print >= 0.5 and last:
                t_print = time.monotonic()
                parts = []
                for name in ("J1", "J2", "J3", "J4", "J5", "J6", "J7", "G"):
                    r = last.get(name)
                    if r:
                        parts.append(f"{name} {deg(r['q']):+7.2f}° {r['t']:+5.2f}Nm {r['trot']}C" +
                                     (f" v{r['v']:+.2f}" if name == "J7" else ""))
                print(" | ".join(parts), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        s.close()


def main():
    a = sys.argv[1:]
    if not a:
        print(__doc__); return
    c = a[0]
    if c == "check":
        cmd_check()
    elif c == "regs":
        cmd_regs()
    elif c == "watch":
        cmd_watch()
    elif c == "view":
        cmd_view()
    elif c == "mark" and len(a) == 2:
        cmd_mark(a[1])
    elif c == "plan":
        cmd_plan(float(a[1]) if len(a) > 1 else 0.3)
    elif c == "setzero":
        cmd_setzero(force="--force" in a)
    elif c == "verify":
        cmd_verify()
    elif c == "sniff":
        cmd_sniff(float(a[1]) if len(a) > 1 else 30.0)
    else:
        print(__doc__)


if __name__ == "__main__":
    main()
