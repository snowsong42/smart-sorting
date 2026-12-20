"""reboot 实验采集器（指令第 3 节）。

状态机：IDLE → MONITOR → INFLIGHT(一次一条) → RECONNECT(≤15s) → PASSIVE(≤90s) → IDLE。
- 设备识别：USB 序列号优先（367C376C3034），COM9 仅作线索。
- 115200 8N1；全程事件落盘（JSONL）：主机单调时间、绝对时间、方向、
  断开、重连、原始字节。收到即写即 flush，退出/崩溃不丢已收数据。
- 不用固定 sleep 判定完成：输出静默或终态行驱动状态迁移。
- 启动终态（调试版）：`INIT READY` 或 `INIT failed=`；90s 未见终态记异常
  并停止自动发令。15s 重连上限同样只约束主机脚本。

用法：
  python collector.py listen <输出.jsonl>              # 纯监听，Ctrl+C 结束
  python collector.py run <输出.jsonl> <计划文件>       # 按计划采集
计划文件每行：
  cmd <文本>       发送一条命令（在途直至静默）
  reboot           完整 reboot 周期（断开重连+被动收流+终态+status 确认）
  sleep <秒>       主机等待（记录 note 事件）
  raw <秒>         纯监听指定秒数（不发命令）
"""
import json
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

SERIAL_NUMBER = "367C376C3034"
CLUE_PORT = "COM9"
BAUD = 115200
RECONNECT_LIMIT_S = 15.0
PASSIVE_LIMIT_S = 90.0
QUIET_S = 1.0            # 在途命令的输出静默判定
FINAL_PATTERNS = ("INIT READY", "INIT failed=")


def t_mono() -> float:
    return time.monotonic()


def find_port():
    """序列号优先；无序列号匹配时才允许 COM9 线索。"""
    ports = list(list_ports.comports())
    for p in ports:
        if p.serial_number == SERIAL_NUMBER:
            return p.device
    for p in ports:
        if p.device == CLUE_PORT and "USB" in (p.description or ""):
            return p.device
    return None


class Recorder:
    """事件落盘：每条即写即 flush。"""

    def __init__(self, path: Path):
        self.path = path
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.f = self.path.open("a", encoding="utf-8")
        self.t0 = t_mono()

    def ev(self, ev: str, data: str = "") -> None:
        rec = {"t_mono": round(t_mono() - self.t0, 3),
               "t_abs": time.strftime("%Y-%m-%dT%H:%M:%S"),
               "ev": ev, "data": data}
        self.f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        self.f.flush()

    def note(self, msg: str) -> None:
        self.ev("note", msg)
        print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def open_port(rec: Recorder):
    name = find_port()
    if not name:
        return None
    try:
        port = serial.Serial(name, BAUD, timeout=0.05, write_timeout=2)
        rec.ev("open", name)
        return port
    except serial.SerialException as exc:
        rec.ev("open_fail", f"{name}: {exc}")
        return None


def read_available(port, rec: Recorder, buf: list) -> bool:
    """读取当前可用字节；返回 False 表示设备已断开。"""
    try:
        data = port.read(4096)
    except serial.SerialException:
        rec.ev("detach")
        return False
    if data:
        rec.ev("rx", data.decode("ascii", errors="backslashreplace"))
        buf.append(data.decode("ascii", errors="replace"))
    return True


def drain(port, rec: Recorder, quiet_s: float, max_s: float) -> str:
    """在途收集：读到静默 quiet_s 或超时。返回累计文本。"""
    buf, start, last_rx = [], t_mono(), t_mono()
    while t_mono() - start < max_s:
        if not read_available(port, rec, buf):
            return "".join(buf)
        if buf and t_mono() - last_rx < quiet_s:
            last_rx = t_mono() if buf and port.in_waiting == 0 else last_rx
        if t_mono() - last_rx >= quiet_s and port.in_waiting == 0:
            break
    return "".join(buf)


class Session:
    def __init__(self, rec: Recorder):
        self.rec = rec
        self.port = None
        self.abnormal = False

    def connect(self, what: str) -> bool:
        port = open_port(self.rec)
        if port:
            self.port = port
            self.rec.note(f"{what}: 已连接 {port.name}")
            return True
        return False

    def ensure(self, what: str) -> bool:
        if self.port is None:
            return self.connect(what)
        return True

    def send(self, cmd: str) -> str:
        """一条在途命令（收不到文字属比赛版正常，禁止补发）。"""
        if not self.ensure("send"):
            self.abnormal = True
            return ""
        self.rec.ev("cmd", cmd)
        try:
            self.port.write((cmd + "\n").encode())
        except serial.SerialException:
            self.rec.ev("detach")
            self.port = None
            self.abnormal = True
            return ""
        out = drain(self.port, self.rec, QUIET_S, 10.0)
        if out:
            self.rec.note(f"回复 {len(out)} 字节")
        return out

    def reboot_cycle(self) -> dict:
        """完整 reboot 周期：监听中发一次 reboot，按序列号重连，被动收流。"""
        if not self.ensure("reboot"):
            self.abnormal = True
            return {"ok": False, "why": "no port"}
        result = {"ok": False, "why": "", "reconnected": False,
                  "final": "", "passive_s": 0.0}
        self.rec.ev("cmd", "reboot")
        try:
            self.port.write(b"reboot\n")
        except serial.SerialException:
            self.rec.ev("detach")
        # 不等待 REBOOTING；立即进入断开/重连跟踪
        t0 = t_mono()
        while t_mono() - t0 < RECONNECT_LIMIT_S:
            try:
                if self.port is not None:
                    buf = []
                    if not read_available(self.port, self.rec, buf):
                        self.port = None
                time.sleep(0.05)
            except serial.SerialException:
                self.port = None
            if self.port is None:
                name = find_port()
                if name:
                    port = open_port(self.rec)
                    if port:
                        self.port = port
                        result["reconnected"] = True
                        result["passive_s"] = round(t_mono() - t0, 2)
                        self.rec.note(f"重连 {name}（断开后 {result['passive_s']}s）")
                        break
        else:
            result["why"] = "reconnect timeout"
            self.abnormal = True
            self.rec.note("!! 15s 内未重连：异常，停止自动发令")
            return result
        # 被动收流至终态或 90s
        buf, start = [], t_mono()
        while t_mono() - start < PASSIVE_LIMIT_S:
            if not read_available(self.port, self.rec, buf):
                # 收流中再次断开：视为异常
                result["why"] = "detached during passive"
                self.abnormal = True
                self.rec.note("!! 被动收流中断开：异常")
                return result
            text = "".join(buf)
            for pat in FINAL_PATTERNS:
                if pat in text:
                    result["ok"] = True
                    result["final"] = pat
                    result["passive_s"] = round(t_mono() - t0, 2)
                    self.rec.note(f"启动终态：{pat}（reboot 后 {result['passive_s']}s）")
                    break
            if result["ok"]:
                break
            time.sleep(0.05)
        else:
            result["why"] = "no final state in 90s"
            self.abnormal = True
            self.rec.note("!! 90s 未见启动终态：异常，停止自动发令")
        return result

    def close(self):
        if self.port:
            try:
                self.port.close()
            except serial.SerialException:
                pass
            self.port = None


def run_plan(rec: Recorder, plan_path: Path) -> int:
    session = Session(rec)
    if not session.connect("初始"):
        rec.note("!! 未找到设备，退出")
        return 2
    rc = 0
    for raw in plan_path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if session.abnormal:
            rec.note(f"!! 异常状态，跳过计划行：{line}")
            rc = 1
            continue
        parts = line.split(maxsplit=1)
        op = parts[0]
        arg = parts[1] if len(parts) > 1 else ""
        if op == "cmd":
            session.send(arg)
        elif op == "reboot":
            session.reboot_cycle()
        elif op == "sleep":
            sec = float(arg)
            rec.ev("note", f"sleep {sec}s")
            end = t_mono() + sec
            while t_mono() < end and session.port is not None:
                buf = []
                if session.port is None or not read_available(session.port, rec, buf):
                    session.port = None
                    rec.note("!! sleep 期间断开")
                    break
                time.sleep(0.05)
        elif op == "raw":
            sec = float(arg)
            rec.ev("note", f"raw listen {sec}s")
            end = t_mono() + sec
            while t_mono() < end:
                if session.port is None:
                    name = find_port()
                    session.port = open_port(rec) if name else None
                    if session.port:
                        rec.note(f"监听中重连 {session.port.name}")
                    time.sleep(0.1)
                    continue
                if not read_available(session.port, rec, []):
                    session.port = None
                time.sleep(0.05)
        else:
            rec.note(f"!! 未知计划行：{line}")
    session.close()
    return rc


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    mode, out_path = sys.argv[1], Path(sys.argv[2])
    rec = Recorder(out_path)
    if mode == "listen":
        session = Session(rec)
        if not session.connect("监听"):
            return 2
        try:
            while True:
                if not read_available(session.port, rec, []):
                    session.port = None
                    rec.note("断开，等待重连…")
                time.sleep(0.05)
                if session.port is None:
                    name = find_port()
                    if name:
                        session.connect("重连")
        except KeyboardInterrupt:
            rec.note("手动结束")
        session.close()
        return 0
    if mode == "run":
        if len(sys.argv) < 4:
            print(__doc__)
            return 2
        return run_plan(rec, Path(sys.argv[3]))
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main())