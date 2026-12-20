"""A/B/C 矩阵真机驱动（指令第 4 节）。

前置检查不过则该轮 reboot 不执行并记原因；goto 被拒/未到位记为有效；
连续 2 个启动周期失败即停止；异常时发一次 stop 并退出。每轮后静置 20s
并记录实际间隔。所有事件走 collector 落盘。
"""
import json
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from collector import Session, Recorder, read_available, FINAL_PATTERNS

OUT = Path(__file__).parent / "matrix.jsonl"
PLAN = [  # (标签, 开度)；0=闭合起点（直接 reboot）
    ("A1", 0), ("B1", 1000), ("B2", 2600), ("B3", 300),
    ("C1a", 0), ("C1b", 1000), ("C1c", 2600), ("C1d", 300),
    ("C2a", 2600), ("C2b", 300), ("C2c", 0), ("C2d", 1000),
]
SETTLE_S = 20.0


def wait_quiet(port, rec, seconds):
    """静置期保持读流（丢弃驱动为 GD 统计，不丢事件）。"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        read_available(port, rec, [])
        time.sleep(0.05)


def get_status(s: Session, rec: Recorder) -> dict:
    s.rec.ev("cmd", "status")
    try:
        s.port.write(b"status\n")
    except Exception:
        return {}
    buf, start = [], time.monotonic()
    while time.monotonic() - start < 3.0:
        try:
            read_available(s.port, rec, buf)
        except Exception:
            return out_err()
        text = "".join(buf)
        if "INIT=" in text and "BAD_CRC" in text:   # status 两行齐
            break
        time.sleep(0.05)
    text = "".join(buf)
    out = {"raw": text}
    for key, pat in [("init", r"INIT=(\w+)"), ("fault", r"FAULT=(\d+)"),
                     ("moving", r"MOVING=(\d+)"), ("cal", r"CAL=(\d+)"),
                     ("base_ok", r"BASE_OK=(\d)"), ("hold", r"HOLD=(\d)"),
                     ("net", r"GRIP_NET=(-?\d+)"), ("flags", r"GRIP_FLAGS=([0-9A-F]+)")]:
        m = re.search(pat, text)
        out[key] = m.group(1) if m else None
    return out


def out_err():
    return {"init": None}


def ready_ok(st: dict) -> bool:
    return (st.get("init") == "READY" and st.get("cal") == "1"
            and st.get("fault") == "0" and st.get("moving") == "0"
            and st.get("base_ok") == "1" and st.get("hold") == "0")


def run():
    rec = Recorder(OUT)
    s = Session(rec)
    if not s.connect("矩阵"):
        return 2
    consecutive_fail = 0
    summary = []
    for label, opening in PLAN:
        if s.abnormal:
            rec.note(f"!! 会话异常，停止矩阵。剩余轮次未执行：{label} 之后")
            break
        if consecutive_fail >= 2:
            rec.note("!! 连续两个启动周期失败，结束真机基线")
            break
        rec.note(f"==== 轮 {label} 起点 {opening} ====")
        st0 = get_status(s, rec)
        rec.ev("pre_status", json.dumps(st0, ensure_ascii=False))
        if not ready_ok(st0):
            rec.note(f"!! 前置检查不过 {st0}，本轮 reboot 不执行")
            summary.append({"label": label, "opening": opening,
                            "skipped": "pre_check", "pre": st0})
            consecutive_fail += 1
            continue
        if opening != 0:
            ok_goto = s.send(f"grip goto {opening}")
            rec.note(f"goto 回复 {len(ok_goto)} 字节")
            time.sleep(6.0)   # 机械到位余量（期间事件照常落盘）
            st1 = get_status(s, rec)
            rec.ev("goto_status", json.dumps(st1, ensure_ascii=False))
            try:
                net = int(st1.get("net") or "999999")
            except ValueError:
                net = 999999
            if not (opening - 20 <= net <= opening + 20):
                rec.note(f"!! goto 未确认到位 net={st1.get('net')} 目标 {opening}"
                         f"——记为拒绝起点，本轮不 reboot")
                summary.append({"label": label, "opening": opening,
                                "skipped": f"goto net={st1.get('net')}", "pre": st0})
                continue
            rec.note(f"起点确认 net={net}")
        else:
            rec.note("闭合起点：直接 reboot（基准沿用刚核实的 GRIP_NET=0）")
        # reboot 周期
        result = s.reboot_cycle()
        rec.ev("cycle_result", json.dumps(result, ensure_ascii=False))
        # 终态后确认
        time.sleep(2.0)
        st2 = get_status(s, rec)
        rec.ev("post_status", json.dumps(st2, ensure_ascii=False))
        rec.note(f"终态后: {st2.get('init')} BASE_OK={st2.get('base_ok')} "
                 f"NET={st2.get('net')} CAL={st2.get('cal')} FAULT={st2.get('fault')}")
        if result.get("final") == "INIT READY" and st2.get("init") == "READY":
            consecutive_fail = 0
        elif result.get("final", "").startswith("INIT failed"):
            consecutive_fail += 1
        # 静置 20s（记录实际间隔）
        t_settle = time.monotonic()
        wait_quiet(s.port, rec, SETTLE_S)
        rec.note(f"静置完成 实际 {time.monotonic()-t_settle:.1f}s")
        summary.append({"label": label, "opening": opening, "cycle": result,
                        "post": st2})
        if (st2.get("flags") and int(st2["flags"], 16) & 0x30):
            rec.note("!! 保护位置位，发一次 stop 并终止矩阵")
            try:
                s.port.write(b"stop\n")
            except Exception:
                pass
            break
    s.close()
    rec.note(f"矩阵结束：{json.dumps(summary, ensure_ascii=False)[:2000]}")
    Path("matrix_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(run())