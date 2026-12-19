"""夹爪回零实验串口驱动：发命令、带主机时间戳记录全部输出。

用法：python exp_serial.py <输出日志路径> [命令1;命令2;...]
不带命令时只采集当前输出 3 秒。reboot 后 USB 会重新枚举，本脚本
在发送 reboot 后会按序列号等待重连并继续记录。
"""
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

SERIAL_NUMBER = "367C376C3034"
BAUD = 115200


def find_port():
    for p in list_ports.comports():
        if p.serial_number == SERIAL_NUMBER:
            return p.device
    return None


def wait_port(deadline_s=30.0):
    end = time.monotonic() + deadline_s
    while time.monotonic() < end:
        port = find_port()
        if port:
            return port
        time.sleep(0.5)
    return None


def drain(port, log, quiet_s=1.2, max_s=30.0):
    """读到静默 quiet_s 为止，全部写入 log（带主机时间戳）。

    设备断开（reboot 时 USB 消失）抛 SerialException，返回 None 表示已断开。
    """
    start = time.monotonic()
    last_rx = time.monotonic()
    buf = b""
    while time.monotonic() - start < max_s:
        try:
            chunk = port.read(4096)
        except serial.SerialException:
            log.write(buf.decode("ascii", errors="replace"))
            log.write("--- device detached ---\n")
            log.flush()
            return None
        if chunk:
            last_rx = time.monotonic()
            buf += chunk
        elif time.monotonic() - last_rx >= quiet_s:
            break
    if buf:
        stamp = time.strftime("%H:%M:%S")
        log.write(f"--- host {stamp} ---\n")
        log.write(buf.decode("ascii", errors="replace"))
        log.flush()
        return buf.decode("ascii", errors="replace")
    return ""


def main():
    out_path = Path(sys.argv[1])
    commands = sys.argv[2].split(";") if len(sys.argv) > 2 and sys.argv[2] else []
    out_path.parent.mkdir(parents=True, exist_ok=True)
    port_name = wait_port()
    if not port_name:
        print("ERR device not found")
        return 2
    print(f"port={port_name}")
    with serial.Serial(port_name, BAUD, timeout=0.3, write_timeout=2) as port, \
            out_path.open("a", encoding="utf-8") as log:
        log.write(f"=== session {time.strftime('%Y-%m-%d %H:%M:%S')} port={port_name} ===\n")
        drain(port, log, quiet_s=0.5, max_s=3.0)  # 清残留
        for cmd in commands:
            cmd = cmd.strip()
            if not cmd:
                continue
            log.write(f">>> {cmd}\n")
            log.flush()
            port.write((cmd + "\n").encode())
            port.flush()
            result = drain(port, log)
            if cmd == "reboot":
                if result is None:
                    log.write("!!! USB detached as expected\n")
                # USB 断开重连，等待新枚举
                try:
                    port.close()
                except serial.SerialException:
                    pass
                new_port = wait_port(30.0)
                if not new_port:
                    log.write("!!! device did not return after reboot\n")
                    print("ERR no return after reboot")
                    return 1
                time.sleep(1.0)  # 等 CDC 稳定
                port = serial.Serial(new_port, BAUD, timeout=0.3, write_timeout=2)
                log.write(f"=== reconnected on {new_port} ===\n")
                drain(port, log, quiet_s=2.0, max_s=25.0)  # 记录开机流程
    print("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())