"""USB CDC adapter for release/src/logic/console.cpp. No movement on connect.

Release 的 status 只有四行：
  INIT=... / XY10=...,... Z_US=... GRIP_NET=... BASE_OK=... HOLD=...
  M1=flags/rpm M2=flags/rpm ... / OMEGA state=...
Z 的上/下限主控不再在 status 里给，读同工程 src/config.h 的 servoUpLimitUs / zProbeMaxUs。
"""
from dataclasses import dataclass
import math
from pathlib import Path
import re
import time

FW_CONFIG = Path(__file__).resolve().parent.parent / "src" / "config.h"


def _config_number(name, default):
    try:
        text = FW_CONFIG.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return default
    match = re.search(r"\b" + re.escape(name) + r"\s*=\s*(-?\d+)", text)
    return int(match.group(1)) if match else default


def z_limits():
    return _config_number("zProbeMaxUs", 2150), _config_number("servoUpLimitUs", 1680)

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = list_ports = None


def ports():
    return list(list_ports.comports()) if list_ports else []


def connect(name):
    if serial is None:
        raise RuntimeError("缺少 pyserial，请运行 python -m pip install pyserial")
    return serial.Serial(name, 115200, timeout=0, write_timeout=0.15)


@dataclass(frozen=True)
class Feedback:
    x: float
    y: float
    z: int
    z_max: int
    grip: int
    grip_base: bool
    ready_xy: bool
    reason: str

    @property
    def idle(self):
        return not self.reason


def parse_status(lines):
    """Only accept one complete release status (INIT + XY10 + M1 + OMEGA rows)."""
    def fields(prefix):
        line = next(s for s in lines if s.startswith(prefix))
        return dict(word.split("=", 1) for word in line.split() if "=" in word)

    try:
        init = fields("INIT=")
        xy = fields("XY10=")
        motor_line = next(s for s in lines if s.startswith("M1="))
        omega = fields("OMEGA state=")["state"]
        match = re.search(r"M1=([0-9A-Fa-f]+)/([+-]?\d+)\s+M2=([0-9A-Fa-f]+)/([+-]?\d+)",
                          motor_line)
        if not match:
            return None
        x10, y10 = map(int, xy["XY10"].split(","))
        x, y = x10 / 10.0, y10 / 10.0
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        z = int(xy["Z_US"])
        z_max, z_up = z_limits()
        grip = int(xy["GRIP_NET"])
        base = xy["BASE_OK"] == "1"
        init_name = init["INIT"]
        reason = ""
        if init_name == "STOPPED":
            reason = "STOP 已锁存 · 需先 home"
        elif init_name in ("WAIT", "XY", "GRIP", "PARK"):
            reason = "回零中"
        elif init["FAULT"] != "0":
            reason = "故障 " + init["FAULT"]
        elif omega not in ("IDLE", "DONE", "PAUSED"):
            reason = "OMEGA " + omega
        elif init["HOME_STAGE"] != "0":
            reason = "回零中"
        elif init["CAL"] != "1":
            reason = "未回零"
        elif init["MOVING"] != "0" or init["STATE"] == "3":
            reason = "运动中"
        elif init["STATE"] == "4":
            reason = "停止中"
        elif init["STATE"] == "5":
            reason = "故障"
        elif init["STATE"] != "2":
            reason = "未就绪 · STATE " + init["STATE"]
        elif int(match.group(2)) != 0 or int(match.group(4)) != 0:
            reason = "等待电机静止"
        elif xy["HOLD"] == "1":
            reason = "夹持中"
        return Feedback(x, y, z, z_max, grip, base, reason == "" and z <= z_up, reason)
    except (KeyError, ValueError, StopIteration):
        return None


class Link:
    """One outstanding status query. Never queue or retry motion commands."""
    def __init__(self, port, log, clock=time.monotonic):
        self.port, self.log, self.clock = port, log, clock
        self.buffer = bytearray()
        self.rows = []
        self.sent = None
        self.poll_at = self.valid_after = 0
        self.received = 0
        self.last = None
        self.on_read = None

    @property
    def current(self):
        if self.clock() - self.received <= 1.2:
            return self.last
        return None

    def _write(self, command):
        raw = (command + "\n").encode("ascii")
        if self.port.write(raw) != len(raw):
            raise OSError("串口写入不完整")

    def command(self, cmd):
        if cmd != "stop":
            state = self.current
            if self.on_read or not state or not state.idle:
                return False
            if cmd.startswith(("step ", "go ")) and not state.ready_xy:
                return False
        self.on_read = self.last = None
        self.valid_after = self.poll_at = self.clock() + (0.45 if cmd.startswith("z ") else 0.16)
        self._write(cmd)
        self.log("→ " + cmd.replace("\n", "  "))
        return True

    def measure(self, callback):
        # Do not reuse the cached display or a reply already in flight.
        if self.on_read or not self.current or not self.current.idle:
            return False
        self.on_read = callback
        self.valid_after = self.poll_at = self.clock()
        if self.sent is not None:
            self.valid_after = max(self.valid_after, self.sent + 0.001)
        return True

    def tick(self):
        now = self.clock()
        if self.port.in_waiting:
            self.buffer.extend(self.port.read(min(self.port.in_waiting, 16384)))
            while b"\n" in self.buffer:
                row, _, self.buffer = self.buffer.partition(b"\n")
                self._line(row.decode("utf-8", "replace").strip().lstrip("> "))
            if len(self.buffer) > 4096:
                self.buffer.clear()
        if self.sent is not None and now - self.sent > 1.5:
            self.sent = self.last = None
            self.rows.clear()
            self._finish(None)
            self.poll_at = now + 0.5
        if self.sent is None and now >= max(self.poll_at, self.valid_after):
            self._write("status")
            self.sent = now

    def _finish(self, value):
        callback, self.on_read = self.on_read, None
        if callback:
            callback(value)

    def _line(self, row):
        if row.startswith(("ERR", "STOP", "GO XY10=", "STEP10=", "Z_US=", "GRIP move queued=",
                           "GRIP_GOTO", "GRIP_RECOVER", "GRIP_BASE", "GRIP_PREOPEN", "Z_UP=")) \
                or "INIT failed" in row:
            self.log(row)
        if self.sent is None:
            return
        if row.startswith("INIT="):
            self.rows = [row]
        elif self.rows and row.startswith(("XY10=", "M1=", "OMEGA ")):
            self.rows.append(row)
            if row.startswith("OMEGA "):
                sent, self.sent = self.sent, None
                reply = parse_status(self.rows)
                self.rows.clear()
                if sent >= self.valid_after and self.clock() - sent < 1.2:
                    self.last, self.received = reply, self.clock()
                    self.poll_at = self.received + (0.65 if reply and reply.idle else 0.32)
                    self._finish(reply)
                elif sent >= self.valid_after:
                    self.last = None
                    self._finish(None)
                    self.poll_at = self.clock() + 0.1

