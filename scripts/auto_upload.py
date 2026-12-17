"""PlatformIO upload helper: USB CDC command -> STM32 ROM DFU -> firmware.

The script deliberately refuses ambiguous ports/devices. It never changes
option bytes or performs a mass erase.
"""

from __future__ import annotations

import os
import re
import subprocess
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports


APP_VID = 0x0483
APP_PID = 0x5740
DFU_ID = "0483:df11"


def matching_ports() -> list[str]:
    return [
        port.device
        for port in list_ports.comports()
        if port.vid == APP_VID and port.pid == APP_PID
    ]


def dfu_devices(dfu_util: Path) -> list[str]:
    result = subprocess.run(
        [str(dfu_util), "-l"], capture_output=True, text=True, timeout=15
    )
    output = result.stdout + result.stderr
    return [
        line for line in output.splitlines()
        if "Found DFU:" in line and re.search(r"\[0483:df11\]", line, re.I)
    ]


def wait_for_dfu(dfu_util: Path, seconds: float = 20.0) -> None:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        devices = dfu_devices(dfu_util)
        # dfu-util lists each alternate setting separately, so one physical
        # STM32 may legitimately produce several matching lines.
        if devices:
            print("STM32 ROM DFU found (0483:DF11).", flush=True)
            return
        time.sleep(0.5)
    raise RuntimeError("DFU 0483:DF11 did not appear within 20 s")


def request_dfu(port_name: str) -> None:
    print(f"Requesting ROM DFU through {port_name}...", flush=True)
    try:
        with serial.Serial(port_name, 115200, timeout=1, write_timeout=2) as port:
            port.reset_input_buffer()
            time.sleep(0.2)
            port.write(b"DFU\n")
            port.flush()
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                try:
                    line = port.readline().decode("ascii", errors="replace").strip()
                except serial.SerialException:
                    break  # USB may already have detached.
                if line:
                    print(f"Device: {line}", flush=True)
                if line.startswith("ERR motion active"):
                    raise RuntimeError("Stop CoreXY/gripper motion before uploading")
                if line == "ENTERING_DFU":
                    break
    except serial.SerialException as exc:
        raise RuntimeError(
            f"Cannot open {port_name}: {exc}. Close the serial monitor first."
        ) from exc


def main() -> int:
    if len(sys.argv) != 3:
        print("Usage: auto_upload.py firmware.bin dfu-util.exe", file=sys.stderr)
        return 2
    firmware, dfu_util = map(Path, sys.argv[1:])
    if not firmware.is_file() or not dfu_util.is_file():
        print("Firmware or dfu-util file does not exist.", file=sys.stderr)
        return 2

    port_override = os.environ.get("AUTO_DFU_PORT", "").strip()
    ports = matching_ports()
    if port_override:
        if port_override.upper() not in {p.upper() for p in ports}:
            print(f"{port_override} is not this project's USB CDC device.", file=sys.stderr)
            return 2
        port_name = port_override
    elif len(ports) == 1:
        port_name = ports[0]
    elif len(ports) > 1:
        print(f"Multiple matching COM ports: {ports}. Set AUTO_DFU_PORT.", file=sys.stderr)
        return 2
    elif dfu_devices(dfu_util):
        port_name = None  # Already in ROM DFU, e.g. after a prior failed attempt.
        print("Device is already in ROM DFU; uploading directly.", flush=True)
    else:
        print(
            "No project USB CDC device or STM32 ROM DFU found. "
            "For first upload, follow the BT0/bootstrap steps in README.md.",
            file=sys.stderr,
        )
        return 2

    try:
        if port_name:
            request_dfu(port_name)
        wait_for_dfu(dfu_util)
        print("Writing STM32 CoreXY + light firmware...", flush=True)
        result = subprocess.run(
            [
                str(dfu_util), "-d", DFU_ID, "-a", "0",
                "-s", "0x08000000:leave", "-D", str(firmware),
            ]
        )
        # This board previously returned a DFU status error on :leave. Check
        # whether the application actually appeared before judging that error.
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            if matching_ports():
                print("USB CDC returned. Check D2 for ~0.75 s blinking.", flush=True)
                return 0
            time.sleep(0.5)
        if result.returncode:
            print("Write or DFU exit failed. Keep the full terminal log.", file=sys.stderr)
            return result.returncode
        print(
            "DFU write succeeded but USB CDC did not return. Check D2. "
            "If still in DFU, press RST once and report the result.",
            file=sys.stderr,
        )
        return 1
    except (RuntimeError, subprocess.TimeoutExpired) as exc:
        print(f"Upload stopped: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
