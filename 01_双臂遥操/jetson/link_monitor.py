#!/usr/bin/env python3
"""OpenArm teleop link monitor (read-only, low resource).

Logs WHEN and WHY teleop drops: wired link flaps, USB disconnects / power-cycles,
CAN adapter loss, watchdog faults, gateway receive gaps, camera/record process
changes, input power. Writes only on change. Never sends CAN, never publishes ROS,
never changes any setting.  Author: Claude, 2026-12-20.
Log: ~/openarm_link_monitor/logs/YYYYMMDD.log (30 MB/day cap, 30 days kept)
"""
import glob, json, os, re, select, socket, subprocess, tempfile, time

HOME = os.path.expanduser("~")
LOGDIR = os.path.join(HOME, "openarm_link_monitor", "logs")
FOLLOWER_LOG = "/tmp/openarm_bimanual_follower.log"
RUNTIME_SOCK = "/tmp/openarm_remote_runtime.sock"
DAY_CAP = 30 * 1024 * 1024          # stop writing after 30 MB per day
KERN_KEEP = re.compile(r"usb|kcan|xhci|hub|r816|eno1|enx|can[0-9]|over-?current|fusb|power cycle|uvc|throttl|oc_|under.?volt|brown", re.I)
KERN_DROP = re.compile(r"did not claim interface|Failed to query \(GET_|ADDRCONF", re.I)
USB_WATCH = ("PCAN", "ZQWL", "Orbbec", "Gemini", "Multi-Touch", "LAN", "Hub")
PROC_WATCH = {
    "teleop_launch": "bimanual_follower.launch.py",
    "teleop_gateway": "remote-teleop-follower --enable",
    "teleop_controller": "openarm_gravity_pd_node",
    "watchdog": "remote-teleop-follower-watchdog",
    "camera_service": "jetson_orbbec_rgbd_service",
    "record_manager": "jetson_record_manager",
    "record_bridge": "follower_record_bridge|robot_bridge",
    "maturity_photos": "mushroom_photos|maturity_stills|rgbd_scan|left_wrist_video",
}
IO_KEYS = ("heartbeat_timeouts", "accepted_sequence_gaps", "rx_invalid", "rx_rejected",
           "rx_discarded", "rx_resyncs", "rx_kernel_stale", "worker_error")
IO_MAX_KEYS = ("max_valid_action_gap_ns", "max_accepted_sender_gap_ns", "max_queue_delay_ns",
               "max_control_tick_gap_ns", "max_worker_gap_ns")


class Log:
    def __init__(self):
        os.makedirs(LOGDIR, exist_ok=True)
        self.day = None; self.f = None; self.size = 0; self.capped = False

    def write(self, cat, msg):
        now = time.time()
        day = time.strftime("%Y%m%d", time.localtime(now))
        if day != self.day:
            if self.f: self.f.close()
            path = os.path.join(LOGDIR, day + ".log")
            self.f = open(path, "a", buffering=1); self.day = day
            self.size = os.path.getsize(path); self.capped = False
            # retention: keep 30 days of logs
            cutoff = now - 30 * 86400
            for old in glob.glob(os.path.join(LOGDIR, '*.log')):
                try:
                    if os.path.getmtime(old) < cutoff: os.remove(old)
                except OSError:
                    pass
        if self.size > DAY_CAP:
            if not self.capped:
                self.f.write(f"{time.strftime('%F %T')} [SYS] daily cap reached, logging paused until tomorrow\n")
                self.capped = True
            return
        line = f"{time.strftime('%F %T', time.localtime(now))}.{int(now % 1 * 1000):03d} [{cat}] {msg}\n"
        self.f.write(line); self.size += len(line)


def rd(path, default=None):
    try:
        with open(path) as f: return f.read().strip()
    except OSError:
        return default


def net_state():
    out = {}
    for p in glob.glob("/sys/class/net/*"):
        n = os.path.basename(p)
        if not (n.startswith("eno") or n.startswith("enx") or n.startswith("can")): continue
        s = {"oper": rd(p + "/operstate"), "carrier": rd(p + "/carrier")}
        if not n.startswith("can"): s["speed"] = rd(p + "/speed")
        for k in ("rx_errors", "tx_errors", "rx_dropped", "rx_crc_errors"):
            s[k] = rd(f"{p}/statistics/{k}")
        out[n] = s
    return out


def usb_devices():
    out = {}
    for p in glob.glob("/sys/bus/usb/devices/*-*"):
        if ":" in os.path.basename(p): continue
        prod = rd(p + "/product", "")
        if any(w in prod for w in USB_WATCH):
            out[os.path.basename(p)] = f"{prod} {rd(p + '/speed', '?')}M"
    return out


def udp_rcvbuf_errors():
    lines = rd("/proc/net/snmp", "").splitlines()
    for i, l in enumerate(lines):
        if l.startswith("Udp:") and i + 1 < len(lines) and lines[i + 1].startswith("Udp:"):
            h, v = l.split()[1:], lines[i + 1].split()[1:]
            d = dict(zip(h, v)); return int(d.get("RcvbufErrors", 0)), int(d.get("InErrors", 0))
    return 0, 0


def procs():
    found = {k: False for k in PROC_WATCH}
    pats = {k: re.compile(v) for k, v in PROC_WATCH.items()}
    me = str(os.getpid())
    for p in glob.glob("/proc/[0-9]*/cmdline"):
        if p.split("/")[2] == me: continue
        try:
            with open(p, "rb") as f: cmd = f.read().replace(b"\0", b" ").decode("utf-8", "replace")
        except OSError:
            continue
        if not cmd: continue
        for k, rx in pats.items():
            if not found[k] and rx.search(cmd): found[k] = True
    return found


def gateway_status():
    if not os.path.exists(RUNTIME_SOCK): return None
    path = tempfile.mktemp(prefix="linkmon_", dir="/tmp")
    s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        s.bind(path); s.settimeout(0.3)
        s.sendto(b'{"command":"status"}', RUNTIME_SOCK)
        return json.loads(s.recv(65536))
    except (OSError, ValueError):
        return None
    finally:
        s.close()
        try: os.unlink(path)
        except OSError: pass


def power():
    base = None
    for h in glob.glob("/sys/class/hwmon/hwmon*"):
        if rd(h + "/name") == "ina3221": base = h
    if not base: return None
    v = rd(base + "/in1_input"); c = rd(base + "/curr1_input")
    return (int(v), int(c)) if v and c else None


class Tail:
    """Follow the follower launch log across restarts (file is recreated)."""
    def __init__(self, path):
        self.path = path; self.f = None; self.ino = None; self.first = True

    def lines(self):
        try:
            st = os.stat(self.path)
        except OSError:
            return []
        if self.f is None or st.st_ino != self.ino or st.st_size < self.f.tell():
            if self.f: self.f.close()
            self.f = open(self.path, "r", errors="replace"); self.ino = st.st_ino
            if self.first:
                self.f.seek(0, 2)      # at monitor start: only new events
            self.first = False         # after a restart of the stack: read the new file from the top
        return self.f.readlines()[-200:]


def main():
    log = Log()
    log.write("SYS", f"monitor start pid={os.getpid()}")
    kern = subprocess.Popen(["journalctl", "-k", "-f", "-n", "0", "-o", "short-iso-precise"],
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
    tail = Tail(FOLLOWER_LOG)
    last = {"net": net_state(), "usb": usb_devices(), "proc": procs(), "udp": udp_rcvbuf_errors(),
            "gw_state": None, "io": {}, "pwr_min": None, "pwr_max": None}
    log.write("NET", json.dumps(last["net"], ensure_ascii=False))
    log.write("USB", "present: " + json.dumps(last["usb"], ensure_ascii=False))
    log.write("PROC", json.dumps(last["proc"]))
    kern_window = [time.time(), 0, 0]   # window start, lines written, suppressed
    next_poll = time.time(); next_summary = time.time() + 60
    while True:
        r, _, _ = select.select([kern.stdout], [], [], max(0.0, next_poll - time.time()))
        if r:
            line = kern.stdout.readline()
            if not line:
                log.write("SYS", "journalctl exited, restarting monitor"); return 1
            if KERN_KEEP.search(line) and not KERN_DROP.search(line):
                now = time.time()
                if now - kern_window[0] > 10:
                    if kern_window[2]: log.write("KERN", f"... {kern_window[2]} similar lines suppressed")
                    kern_window[:] = [now, 0, 0]
                if kern_window[1] < 30:
                    log.write("KERN", line.rstrip()[:300]); kern_window[1] += 1
                else:
                    kern_window[2] += 1
            continue
        next_poll += 1.0
        if next_poll < time.time(): next_poll = time.time() + 1.0
        # watchdog / controller events from the follower launch log
        for l in tail.lines():
            if "remote-teleop-follower-watchdog" in l and "{" in l:
                try:
                    j = json.loads(l[l.index("{"):])
                    ff = j.get("first_fault") or {}
                    log.write("WD", f"state={j.get('state')} reason={j.get('reason')!r} fault_bits={j.get('fault_bits')} "
                              f"action_age_ms={(j.get('diagnostics') or {}).get('action_age_ms')} first_fault={ff.get('reason')!r}")
                except ValueError:
                    log.write("WD", l.strip()[:300])
            elif re.search(r"ERROR|FATAL|process has died|Startup homing (timed|reached)|CAN", l):
                log.write("CTRL", l.strip()[:300])
        # wired links + CAN interfaces
        ns = net_state()
        for n in set(ns) | set(last["net"]):
            a, b = last["net"].get(n), ns.get(n)
            if a != b:
                if a is None or b is None or a.get("oper") != b.get("oper") or a.get("carrier") != b.get("carrier") or a.get("speed") != b.get("speed"):
                    log.write("NET", f"{n}: {a} -> {b}")
                else:
                    log.write("NET", f"{n} counters: " + ", ".join(f"{k} {a.get(k)}->{b.get(k)}" for k in b if a.get(k) != b.get(k)))
        last["net"] = ns
        # USB presence
        us = usb_devices()
        for k in set(us) | set(last["usb"]):
            if last["usb"].get(k) != us.get(k):
                log.write("USB", f"{k}: {last['usb'].get(k)} -> {us.get(k)}")
        last["usb"] = us
        # processes (camera / record / teleop): full /proc scan only every 5 s
        tick = last.get('tick', 0) + 1; last['tick'] = tick
        pr = procs() if tick % 5 == 0 else last['proc']
        for k in pr:
            if pr[k] != last["proc"].get(k):
                log.write("PROC", f"{k} {'STARTED' if pr[k] else 'STOPPED'}")
        last["proc"] = pr
        # UDP socket buffer overflows (system wide)
        u = udp_rcvbuf_errors()
        if u != last["udp"]:
            log.write("UDP", f"RcvbufErrors {last['udp'][0]}->{u[0]} InErrors {last['udp'][1]}->{u[1]}")
            last["udp"] = u
        # gateway status (1 Hz, read-only 'status' request)
        if pr.get("teleop_gateway"):
            g = gateway_status()
            if g:
                st = (g.get("state"), g.get("reason"), g.get("fault_bits"))
                if st != last["gw_state"]:
                    log.write("GW", f"state={st[0]} reason={st[1]!r} fault_bits={st[2]} action_age_ms={g.get('action_age_ms')} feedback_age_ms={g.get('feedback_age_ms')}")
                    last["gw_state"] = st
                io = g.get("io_diagnostics") or {}
                ch = [f"{k} {last['io'].get(k)}->{io.get(k)}" for k in IO_KEYS if k in io and io.get(k) != last["io"].get(k) and k in last["io"]]
                ch += [f"{k} {round((last['io'].get(k) or 0)/1e6,1)}->{round(io[k]/1e6,1)}ms" for k in IO_MAX_KEYS
                       if k in io and k in last["io"] and io[k] > (last["io"].get(k) or 0) and io[k] > 50e6]
                if ch: log.write("GW", "io: " + "; ".join(ch))
                last["io"] = io
        else:
            if last["gw_state"] is not None: last["gw_state"] = None; last["io"] = {}
        # input power (Jetson module VDD_IN)
        p = power()
        if p:
            v, c = p
            last["pwr_min"] = v if last["pwr_min"] is None else min(last["pwr_min"], v)
            last["pwr_max"] = c if last["pwr_max"] is None else max(last["pwr_max"], c)
            if v < 11000: log.write("PWR", f"VDD_IN LOW {v} mV, {c} mA")
        if time.time() >= next_summary:
            next_summary += 60
            la = rd("/proc/loadavg", "").split()[:3]
            mem = re.search(r"MemAvailable:\s+(\d+)", rd("/proc/meminfo", "") or "")
            t = rd("/sys/class/thermal/thermal_zone0/temp")
            log.write("SUM", f"load={' '.join(la)} mem_avail={int(mem.group(1))//1024 if mem else '?'}MB "
                      f"cpu_temp={int(t)//1000 if t else '?'}C VDD_IN_min={last['pwr_min']}mV I_max={last['pwr_max']}mA "
                      f"usb={len(last['usb'])} cams={sum('Orbbec' in v or 'Gemini' in v for v in last['usb'].values())} "
                      f"gw={last['gw_state'][0] if last['gw_state'] else '-'}")
            last["pwr_min"] = last["pwr_max"] = None


if __name__ == "__main__":
    raise SystemExit(main())
