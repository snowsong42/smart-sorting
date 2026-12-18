"""USB CDC diagnostics only. No actuator commands or firmware upload."""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import re
import time

ROOT = Path(__file__).resolve().parent
# USB CDC serial for the existing STM32H743, from Windows PnP history.
DEVICE = "367C376C3034"
PATTERN = re.compile(r"\b([A-Za-z0-9_]+)=(.*?)(?=\s+[A-Za-z0-9_]+=|\s+\(flags/rpm\)|$)")
FIELDS = "time INIT STATE FAULT HOME_STAGE MOVING CAL RESET XY10 Z_US GRIP_NET BASE_OK HOLD M1 M2 TARGET_XY10".split()


def rows(lines):
    sample = {}
    for line in lines:
        stamp, _, msg = line.partition(" ")
        fields = dict(PATTERN.findall(msg))
        if "INIT" in fields and "STATE" in fields:
            if "M2" in sample:
                yield sample
            sample = {"time": stamp}
        if sample and ("INIT" in fields or "XY10" in fields or "M1" in fields or "TARGET_XY10" in fields):
            sample.update({k:v for k,v in fields.items() if k in FIELDS and k != "time"})
        if "OMEGA state=" in msg and "M2" in sample:
            yield sample
            sample = {}
    if "M2" in sample:
        yield sample


def export(path):
    with path.with_suffix(".csv").open("w",encoding="utf-8-sig",newline="") as out:
        table = csv.DictWriter(out, fieldnames=FIELDS)
        table.writeheader()
        table.writerows(rows(path.read_text(encoding="utf-8").splitlines()))


def main():
    import serial
    from serial.tools.list_ports import comports
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--wait",type=int,default=10)
    p.add_argument("--seconds",type=int,default=15)
    p.add_argument("--serial",default=DEVICE)
    p.add_argument("--listen",action="store_true",help="receive only, send no queries")
    opt=p.parse_args()
    end=time.monotonic()+max(0,opt.wait)
    while True:
        ports=[d for d in comports() if (d.vid,d.pid)==(0x0483,0x5740) and d.serial_number==opt.serial]
        if len(ports)==1:
            break
        if time.monotonic()>=end:
            raise SystemExit("No unique matching STM32 CDC. No port opened.")
        time.sleep(1)
    dest=ROOT/"captures"
    dest.mkdir(exist_ok=True)
    path=dest/(datetime.now().strftime("%Y%m%d-%H%M%S-%f")+".log")
    print(ports[0].device, path, flush=True)
    with serial.Serial(ports[0].device,115200,timeout=0.1,write_timeout=0.5) as s, path.open("x",encoding="utf-8") as out:
        start=time.monotonic()
        next_query=start+0.5
        confirmed=False
        sent=0
        try:
            while time.monotonic()-start<opt.seconds:
                now=time.monotonic()
                if not opt.listen and now>=next_query:
                    if sent and not confirmed:
                        raise SystemExit("No compatible status response, stopped querying.")
                    # Do not add an empty line before 'status' or execute pending typed text.
                    command=b"log\n" if sent==1 else b"status\n"
                    s.write(command)
                    sent+=1
                    next_query=now+(2 if sent<=2 else 1)
                raw=s.readline(512)
                if raw:
                    text=raw.decode("utf-8",errors="replace").strip()
                    if not text:
                        continue
                    if "INIT=" in text and "FAULT=" in text and "STATE=" in text:
                        confirmed=True
                    out.write(datetime.now().isoformat(timespec="milliseconds")+" "+text+"\n")
                    out.flush()
                    print(text,flush=True)
        except serial.SerialException as exc:
            print("USB error; preserving partial log:", exc,flush=True)
            out.write(datetime.now().isoformat(timespec="milliseconds")+" USB_ERROR "+str(exc)+"\n")
            out.flush()
            raise SystemExit(2)
        finally:
            export(path)


if __name__=="__main__":
    main()
