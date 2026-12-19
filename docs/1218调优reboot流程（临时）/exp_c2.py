"""C2 验收实验：起始开度对照 + 空程电流测量。

矩阵：
  G1 闭合起点: home ×3
  G2 300 脉冲: goto 300 → home ×3
  G3 1000 脉冲: goto 1000 → home ×3
  G4 2600 脉冲: goto 2600 → home ×3
  G5 空程电流: goto 2600 → grip base probe（记录 moving 段电流）
全程带主机时间戳写入一个日志。
"""
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

SERIAL_NUMBER = "367C376C3034"
BAUD = 115200
LOG_PATH = Path(__file__).parent / "trials" / "08-c2-matrix.txt"


def find_port():
    for p in list_ports.comports():
        if p.serial_number == SERIAL_NUMBER:
            return p.device
    return None


def drain(port, log, quiet_s=1.5, max_s=25.0):
    start = time.monotonic()
    last_rx = time.monotonic()
    buf = b""
    while time.monotonic() - start < max_s:
        try:
            chunk = port.read(4096)
        except serial.SerialException:
            return None
        if chunk:
            last_rx = time.monotonic()
            buf += chunk
        elif time.monotonic() - last_rx >= quiet_s:
            break
    if buf:
        log.write(buf.decode("ascii", errors="replace"))
        log.flush()
    return buf.decode("ascii", errors="replace")


def run(port, log, cmd, wait_s):
    log.write(f"\n>>> {cmd}\n")
    log.flush()
    port.write((cmd + "\n").encode())
    port.flush()
    time.sleep(wait_s)
    return drain(port, log, quiet_s=1.5, max_s=10.0)


def main():
    port_name = find_port()
    if not port_name:
        print("ERR device not found")
        return 2
    LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
    with serial.Serial(port_name, BAUD, timeout=0.3, write_timeout=2) as port, \
            LOG_PATH.open("a", encoding="utf-8") as log:
        log.write(f"=== C2 matrix {time.strftime('%Y-%m-%d %H:%M:%S')} ===\n")
        drain(port, log, quiet_s=0.5, max_s=2.0)
        plan = []
        for i in range(3):
            plan.append(("home", 18))
        for opening in (300, 1000, 2600):
            for i in range(3):
                plan.append((f"grip goto {opening}", 5))
                plan.append(("home", 18))
        plan.append(("grip goto 2600", 5))
        plan.append(("grip base probe", 16))
        plan.append(("status", 3))
        plan.append(("log", 3))
        for cmd, wait in plan:
            result = run(port, log, cmd, wait)
            if result is None:
                print("ERR device detached")
                return 1
            print(f"ok: {cmd}")
    print("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())