"""CoreXY fixed-0x6B baseline experiment runner (host side, USB CDC console).

Reads the STM32 console (status/params/log) and, in motion phases, issues
`go X Y` absolute moves. Logs everything into an experiment directory.

Phases:
  precheck : read-only status/params/log + 10 s idle status sampling
  static   : 5 points x 3 rounds x 20 s status sampling (rotating start point)
  motion   : 6 groups (anchor, tangential axis), 5 rounds of +5/0/-5/0 mm

The runner aborts the current group on any FAULT / ERROR / serial loss and
saves partial results. It never sends home/recover/omega or changes parameters.
"""
import argparse
import csv
import datetime
import math
import re
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

DEVICE = "367C376C3034"
BAUD = 115200
OUT_ROOT = Path(__file__).resolve().parent / "trials"

POINTS = [
    ("center", 810, 1000),
    ("xsmall", 150, 1000),
    ("xlarge", 1470, 1000),
    ("ysmall", 810, 150),
    ("ylarge", 810, 1850),
]
POINT_BY_NAME = {n: (x, y) for n, x, y in POINTS}
MOTION_GROUPS = [
    ("center-X", "center", "X"),
    ("center-Y", "center", "Y"),
    ("xsmall-Y", "xsmall", "Y"),
    ("xlarge-Y", "xlarge", "Y"),
    ("ysmall-X", "ysmall", "X"),
    ("ylarge-X", "ylarge", "X"),
]
TRANSIT_SEG_TENTHS = 200  # max 20 mm per axis per segment; transit is split into short segments


def wall():
    return datetime.datetime.now().strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3]


class Abort(Exception):
    pass


class Console:
    def __init__(self, outdir: Path):
        outdir.mkdir(parents=True, exist_ok=True)
        self.outdir = outdir
        self.raw = open(outdir / "raw.log", "a", encoding="utf-8")
        ports = [d for d in list_ports.comports()
                 if (d.vid, d.pid) == (0x0483, 0x5740) and d.serial_number == DEVICE]
        if len(ports) != 1:
            raise SystemExit("no unique matching STM32 CDC (%d found)" % len(ports))
        self.port = ports[0].device
        self.ser = serial.Serial(self.port, BAUD, timeout=0.02, write_timeout=0.5)
        self.pending = b""
        self.notice_buf = []
        time.sleep(0.3)
        self._drain_open()

    def _drain_open(self):
        # Read what the firmware replays on connect (NOTICE replay etc.) into raw.log.
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            self.read_lines(0.05)

    def log(self, text):
        self.raw.write("%s %s\n" % (wall(), text))
        self.raw.flush()

    def send(self, cmd):
        self.ser.write((cmd + "\n").encode("ascii"))
        self.ser.flush()

    def read_lines(self, wait=0.02):
        end = time.monotonic() + wait
        out = []
        while True:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                self.pending += chunk
                while b"\n" in self.pending:
                    line, self.pending = self.pending.split(b"\n", 1)
                    text = line.decode("utf-8", "replace").rstrip("\r")
                    out.append(text)
                    self.log("RX " + text)
                    if any(k in text for k in ("MOVE_REJECT", "MOVE_ABORTED", "MOVE_NOT_SENT",
                                               "MOVE_NO_ACK", "MOVE_DONE_NO_ACK", "STALL", "FAULT=",
                                               "POS_FRAME_REJECT", "POS_REFERENCE_LOST")):
                        self.notice_buf.append(text.strip())
            if time.monotonic() >= end:
                break
        return out

    def status(self, timeout=0.9):
        """Send `status`, collect its lines until the prompt or timeout."""
        t0 = time.monotonic()
        self.send("status")
        got = {}
        while time.monotonic() < t0 + timeout:
            for text in self.read_lines(0.02):
                s = text.strip()
                if s.startswith("INIT="):
                    got["init"] = s
                elif s.startswith("XY10="):
                    got["xy"] = s
                elif s.startswith("M1="):
                    got["m1"] = s
                elif s.startswith("OMEGA state="):
                    got["omega"] = s
            if "init" in got and "xy" in got and "m1" in got and "omega" in got:
                break
        latency = (time.monotonic() - t0) * 1000.0
        ok = "init" in got and "xy" in got and "m1" in got
        st = {"ok": ok, "latency_ms": round(latency, 1), "t": time.monotonic(), "raw": got}
        if not ok:
            return st
        ini = dict(re.findall(r"([A-Za-z0-9_]+)=(\S+)", got["init"]))
        xy = dict(re.findall(r"([A-Za-z0-9_]+)=(\S+)", got["xy"]))
        m = re.findall(r"M1=([0-9A-Fa-f]+)/(-?\d+) M2=([0-9A-Fa-f]+)/(-?\d+)", got["m1"])
        if not m:
            st["ok"] = False
            return st
        st.update({
            "init": ini.get("INIT", ""), "state": int(ini.get("STATE", -1)),
            "fault": int(ini.get("FAULT", -1)), "home_stage": int(ini.get("HOME_STAGE", -1)),
            "step": int(ini.get("STEP", -1)), "moving": int(ini.get("MOVING", -1)),
            "cal": int(ini.get("CAL", -1)), "reset": ini.get("RESET", ""),
            "x10": int(xy.get("XY10", "0,0").split(",")[0]),
            "y10": int(xy.get("XY10", "0,0").split(",")[1]),
            "z_us": int(xy.get("Z_US", -1)), "grip_net": int(xy.get("GRIP_NET", 0)),
            "base_ok": int(xy.get("BASE_OK", 0)), "hold": int(xy.get("HOLD", 0)),
            "m1_flags": int(m[0][0], 16), "m1_rpm": int(m[0][1]),
            "m2_flags": int(m[0][2], 16), "m2_rpm": int(m[0][3]),
        })
        om = got.get("omega", "")
        mm = re.search(r"OMEGA state=(\S+)", om)
        st["omega_state"] = mm.group(1) if mm else "NA"
        return st

    def logcmd(self):
        self.send("log")
        lines = []
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            for text in self.read_lines(0.02):
                lines.append(text)
            if lines and lines[-1].strip() == ">":
                break
        return lines

    def close(self):
        try:
            self.ser.close()
        finally:
            self.raw.close()


class Runner:
    def __init__(self, phase, out=""):
        self.phase = phase
        self.outdir = OUT_ROOT / (out if out else phase)
        self.c = Console(self.outdir)
        self.aborted = None
        self.queries = 0
        self.complete = 0
        self.timeouts = 0
        self.usb_drops = 0
        self.query_f = open(self.outdir / "queries.csv", "a", encoding="utf-8-sig", newline="")
        self.query_w = csv.writer(self.query_f)
        if self.query_f.tell() == 0:
            self.query_w.writerow(["wall_time", "label", "query", "complete", "latency_ms",
                                   "x10", "y10", "fault", "state", "moving", "m1_flags",
                                   "m1_rpm", "m2_flags", "m2_rpm", "omega", "note"])
        self.transit_f = open(self.outdir / "transit.csv", "a", encoding="utf-8-sig", newline="")
        self.transit_w = csv.writer(self.transit_f)
        if self.transit_f.tell() == 0:
            self.transit_w.writerow(["wall_time", "group", "from_point", "to_point", "seg",
                                     "target_x10", "target_y10", "sent", "arrived", "error",
                                     "duration_ms", "final_x10", "final_y10", "fault",
                                     "m1_flags", "m1_rpm", "m2_flags", "m2_rpm", "note"])

    def close(self):
        self.query_f.close()
        self.transit_f.close()
        self.c.close()

    def sample_status(self, label, query_name="status", note=""):
        try:
            st = self.c.status()
        except serial.SerialException as e:
            self.usb_drops += 1
            self.c.log("USB_ERROR " + str(e))
            raise Abort("usb_disconnect")
        self.queries += 1
        if st["ok"]:
            self.complete += 1
            row = [wall(), label, query_name, 1, st["latency_ms"],
                   st.get("x10"), st.get("y10"), st.get("fault"), st.get("state"),
                   st.get("moving"), st.get("m1_flags"), st.get("m1_rpm"),
                   st.get("m2_flags"), st.get("m2_rpm"), st.get("omega_state"), note]
        else:
            self.timeouts += 1
            row = [wall(), label, query_name, 0, st["latency_ms"],
                   "NA", "NA", "NA", "NA", "NA", "NA", "NA", "NA", "NA", "NA", note]
        self.query_w.writerow(row)
        self.query_f.flush()
        return st

    def check_abort(self, st):
        if not st["ok"]:
            return
        if st["fault"] != 0 or st["state"] == 5:
            self.c.log("ABORT fault=%s state=%s" % (st["fault"], st["state"]))
            raise Abort("fault=%s state=%s" % (st["fault"], st["state"]))
        if st["omega_state"] not in ("IDLE", "NA"):
            self.c.log("ABORT omega=%s" % st["omega_state"])
            raise Abort("omega_" + str(st["omega_state"]))

    def go(self, target_x10, target_y10, label, timeout=12.0, settle=0.35, reject_retries=3):
        """Send an absolute `go` and wait until stopped/arrived. Returns record dict.

        A driver rejecting the 0xFD frame (MOVE_REJECT ... no fault, position unchanged)
        is retried with the same absolute target, because no motion happened.
        """
        t0 = time.monotonic()
        cmd = "go %.1f %.1f" % (target_x10 / 10.0, target_y10 / 10.0)
        total_retries = 0
        st = None
        arrived = False
        for outer in range(reject_retries + 1):
            self.c.notice_buf.clear()
            sent_ok = False
            err = ""
            for attempt in range(5):
                self.c.log("TX " + cmd + (" (retry %d)" % attempt if attempt else ""))
                self.c.send(cmd)
                # `go` may block up to ~800 ms (UART quiet wait + waitDriveIdle) before replying.
                end = time.monotonic() + 2.5
                while time.monotonic() < end:
                    for text in self.c.read_lines(0.02):
                        s = text.strip()
                        if s.startswith("GO XY10="):
                            sent_ok = True
                        elif s.startswith("ERR"):
                            err = s
                    if sent_ok or err:
                        break
                if sent_ok or not err.startswith("ERR busy"):
                    break
                err = ""
                time.sleep(0.15)
            if not sent_ok:
                return {"sent": 0, "arrived": 0, "error": err or "no_GO_reply",
                        "duration_ms": round((time.monotonic() - t0) * 1000), "st": None,
                        "retries": total_retries}
            deadline = time.monotonic() + timeout
            st = None
            while time.monotonic() < deadline:
                st = self.sample_status(label, note="go:%s" % cmd)
                if st["ok"]:
                    self.check_abort(st)
                    if st["moving"] == 0 and st["m1_rpm"] == 0 and st["m2_rpm"] == 0:
                        if abs(st["x10"] - target_x10) <= 2 and abs(st["y10"] - target_y10) <= 2:
                            arrived = True
                            break
                time.sleep(0.05)
            if arrived:
                break
            rejected = any(("MOVE_REJECT" in n or "MOVE_ABORTED" in n or "MOVE_NOT_SENT" in n)
                           for n in self.c.notice_buf)
            if rejected and st is not None and st.get("ok") and st["fault"] == 0 and outer < reject_retries:
                total_retries += 1
                self.c.log("RETRY_GO rejected; retry %d" % total_retries)
                time.sleep(0.3)
                continue
            break
        duration = (time.monotonic() - t0) * 1000.0
        if not arrived:
            err = "no_status" if (st is None or not st.get("ok")) else "not_arrived"
            return {"sent": 1, "arrived": 0, "error": err, "duration_ms": round(duration),
                    "st": st, "retries": total_retries}
        # settle, then one confirmation sample (not counted in duration)
        time.sleep(settle)
        st2 = self.sample_status(label, note="confirm")
        if st2["ok"]:
            self.check_abort(st2)
        return {"sent": 1, "arrived": 1, "error": "", "duration_ms": round(duration),
                "st": st2 if st2["ok"] else st, "retries": total_retries}

    def transit(self, from_name, to_x10, to_y10, group="transit", to_name=""):
        """Move to a point in short absolute segments (<=20 mm/axis each)."""
        cur = self.sample_status(group, note="transit_start")
        if not cur["ok"]:
            raise Abort("no_status_before_transit")
        self.check_abort(cur)
        sx, sy = cur["x10"], cur["y10"]
        dx, dy = to_x10 - sx, to_y10 - sy
        n = max(1, int(math.ceil(max(abs(dx), abs(dy)) / float(TRANSIT_SEG_TENTHS))))
        for k in range(1, n + 1):
            if k == n:
                tx, ty = to_x10, to_y10
            else:
                tx = int(round(sx + dx * k / n))
                ty = int(round(sy + dy * k / n))
            r = self.go(tx, ty, group, timeout=12.0)
            st = r["st"]
            self.transit_w.writerow([wall(), group, from_name, to_name, "%d/%d" % (k, n),
                                     tx, ty, r["sent"], r["arrived"], r["error"],
                                     r["duration_ms"],
                                     st["x10"] if st and st.get("ok") else "NA",
                                     st["y10"] if st and st.get("ok") else "NA",
                                     st["fault"] if st and st.get("ok") else "NA",
                                     st["m1_flags"] if st and st.get("ok") else "NA",
                                     st["m1_rpm"] if st and st.get("ok") else "NA",
                                     st["m2_flags"] if st and st.get("ok") else "NA",
                                     st["m2_rpm"] if st and st.get("ok") else "NA",
                                     ("retries=%d" % r.get("retries", 0)) if r.get("retries") else ""])
            self.transit_f.flush()
            if not r["arrived"]:
                raise Abort("transit_not_arrived:%s" % (r["error"] or "unknown"))
        return True


def phase_precheck(r):
    print("PRE-START status/params/log")
    st = r.sample_status("precheck")
    print("init", st.get("init"), "state", st.get("state"), "fault", st.get("fault"),
          "cal", st.get("cal"), "x", st.get("x10"), "y", st.get("y10"), "z", st.get("z_us"))
    r.check_abort(st)
    r.c.send("params")
    time.sleep(0.3)
    r.c.read_lines(0.5)
    print("\n".join(r.c.logcmd()))
    # 10 s idle status sampling
    t0 = time.monotonic()
    rows = []
    while time.monotonic() - t0 < 10.0:
        s = r.sample_status("precheck", note="idle")
        rows.append(s)
        if s["ok"]:
            r.check_abort(s)
        time.sleep(0.5)
    xs = [s["x10"] for s in rows if s.get("ok")]
    ys = [s["y10"] for s in rows if s.get("ok")]
    print("precheck: queries=%d complete=%d timeouts=%d usb_drops=%d" %
          (len(rows), sum(1 for s in rows if s.get("ok")), sum(1 for s in rows if not s.get("ok")),
           r.usb_drops))
    if xs:
        print("precheck: x10 range %d..%d y10 range %d..%d" % (min(xs), max(xs), min(ys), max(ys)))
    print("precheck: m1/m2 rpm nonzero:", sum(1 for s in rows if s.get("ok") and (s["m1_rpm"] or s["m2_rpm"])))


def phase_static(r):
    outdir = r.outdir
    f = open(outdir / "static.csv", "a", encoding="utf-8-sig", newline="")
    w = csv.writer(f)
    if f.tell() == 0:
        w.writerow(["wall_time", "round", "point", "seq", "complete", "latency_ms",
                    "x10", "y10", "fault", "state", "moving", "m1_flags", "m1_rpm",
                    "m2_flags", "m2_rpm", "omega", "note"])
    last_point = "park"
    current = None
    for rnd in range(3):
        order = POINTS[rnd:] + POINTS[:rnd]
        for name, x10, y10 in order:
            if current != (x10, y10):
                r.transit(current_name(last_point, current), x10, y10, group="static-r%d" % (rnd + 1),
                          to_name=name)
                last_point = name
                current = (x10, y10)
            # 20 s sample at this point
            t0 = time.monotonic()
            seq = 0
            while time.monotonic() - t0 < 20.0:
                tq = time.monotonic()
                s = r.sample_status("static-r%d-%s" % (rnd + 1, name), note="20s")
                seq += 1
                ok = s["ok"]
                w.writerow([wall(), rnd + 1, name, seq, 1 if ok else 0, s["latency_ms"],
                            s.get("x10", "NA"), s.get("y10", "NA"), s.get("fault", "NA"),
                            s.get("state", "NA"), s.get("moving", "NA"),
                            s.get("m1_flags", "NA"), s.get("m1_rpm", "NA"),
                            s.get("m2_flags", "NA"), s.get("m2_rpm", "NA"),
                            s.get("omega_state", "NA"), ""])
                f.flush()
                if ok:
                    r.check_abort(s)
                target = time.monotonic() + 1.0
                while time.monotonic() < target:
                    r.c.read_lines(0.02)
            print("static round%d %s done" % (rnd + 1, name), flush=True)
    f.close()


def current_name(last, cur):
    if cur is None:
        for n, x, y in POINTS:
            if (x, y) == cur:
                return n
        return "park"
    for n, x, y in POINTS:
        if (x, y) == cur:
            return n
    return last


def phase_motion(r):
    outdir = r.outdir
    f = open(outdir / "motion.csv", "a", encoding="utf-8-sig", newline="")
    w = csv.writer(f)
    if f.tell() == 0:
        w.writerow(["wall_time", "group", "point", "direction", "round", "seq",
                    "target_x10", "target_y10", "sent", "arrived", "error", "duration_ms",
                    "start_x10", "start_y10", "final_x10", "final_y10", "dev_x10", "dev_y10",
                    "normal_drift_x10", "fault", "m1_flags", "m1_rpm", "m2_flags", "m2_rpm",
                    "note"])
    current = None
    for gname, pname, axis in MOTION_GROUPS:
        ax, ay = POINT_BY_NAME[pname]
        r.transit(current_name(pname, current) if current else "park", ax, ay,
                  group=gname, to_name=pname)
        current = (ax, ay)
        seq = 0
        for rnd in range(1, 6):
            for delta in (50, 0, -50, 0):
                tx = ax + delta if axis == "X" else ax
                ty = ay + delta if axis == "Y" else ay
                direction = ("+" if delta > 0 else ("-" if delta < 0 else "0")) + axis
                cur = r.sample_status(gname, note="before_move")
                if not cur["ok"]:
                    raise Abort("no_status_before_move")
                r.check_abort(cur)
                sx, sy = cur["x10"], cur["y10"]
                res = r.go(tx, ty, gname, timeout=8.0)
                seq += 1
                st = res["st"] if res["st"] and res["st"].get("ok") else None
                if st is None:
                    fx = fy = fault = m1f = m1r = m2f = m2r = "NA"
                    devx = devy = drift = "NA"
                else:
                    fx, fy = st["x10"], st["y10"]
                    devx, devy = tx - fx, ty - fy
                    drift = (fy - ay) if axis == "X" else (fx - ax)
                    fault = st["fault"]
                    m1f, m1r, m2f, m2r = st["m1_flags"], st["m1_rpm"], st["m2_flags"], st["m2_rpm"]
                w.writerow([wall(), gname, pname, direction, rnd, seq, tx, ty,
                            res["sent"], res["arrived"], res["error"], res["duration_ms"],
                            sx, sy, fx, fy, devx, devy, drift, fault, m1f, m1r, m2f, m2r,
                            ("retries=%d" % res.get("retries", 0)) if res.get("retries") else ""])
                f.flush()
                if not res["arrived"]:
                    raise Abort("move_not_arrived:%s" % (res["error"] or "unknown"))
                if st is not None and (abs(devx) > 5 or abs(devy) > 5 or abs(drift) > 5):
                    raise Abort("deviation dev=%s,%s drift=%s" % (devx, devy, drift))
        print("motion group %s done" % gname, flush=True)
    f.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", choices=["precheck", "static", "motion"])
    ap.add_argument("--out", default="", help="output subdirectory under trials/ (default: phase name)")
    args = ap.parse_args()
    r = Runner(args.phase, args.out)
    try:
        if args.phase == "precheck":
            phase_precheck(r)
        elif args.phase == "static":
            phase_static(r)
        elif args.phase == "motion":
            phase_motion(r)
    except Abort as e:
        r.aborted = str(e)
        print("ABORT:", r.aborted, flush=True)
        r.c.log("ABORT_GROUP " + r.aborted)
    finally:
        print("SUMMARY phase=%s queries=%d complete=%d timeouts=%d usb_drops=%d aborted=%s" %
              (args.phase, r.queries, r.complete, r.timeouts, r.usb_drops, r.aborted), flush=True)
        r.close()
    return 0 if r.aborted is None else 2


if __name__ == "__main__":
    sys.exit(main())
