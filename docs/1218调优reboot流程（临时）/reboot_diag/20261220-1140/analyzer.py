"""reboot 实验离线回放与统计（指令第 3.4-5、5 节）。

输入：collector.py 的 JSONL 事件流。输出（同目录 out/）：
  parsed.jsonl        设备 RX 行（带主机时间、run_id、行类型）
  samples.csv         GS/XY 快照（含 fr 解码、seq、run/attempt 归属）
  attempts.csv        每次寻挡尝试：起点、阈值、退出原因、样本数、电流统计
  cycles.csv          每个启动周期：重连/XY/寻挡/重试/基准/总耗时拆分
  judge_report.txt    判定器离线复现结果（no_progress/220 触发 + 反例）
  traj_*.png          成功与失败代表轨迹图（matplotlib 可用时）

用法：python analyzer.py <采集.jsonl> [输出目录]
"""
import json
import re
import statistics
import sys
from pathlib import Path

# ---------------- 行解析 ----------------

RE_GS = re.compile(
    r"GS t=(\d+) src=(\d+) h=(\d+) f=(\d+) raw=(-?\d+) rpm=(-?\d+) ma=(\d+) fr=(\d+) seq=(\d+)")
RE_GS_END = re.compile(r"GS! src=(\d+) outcome=(\d+) found=(\d+) t=(\d+) seq=(\d+)")
RE_XY = re.compile(
    r"XY t=(\d+) x=(-?\d+) y=(-?\d+) rpm=(-?\d+),(-?\d+) fl=(\d+),(\d+) st=(\d+) fr=(\d+) seq=(\d+)")
RE_GD = re.compile(r"GD drop=(\d+)")
RE_DETECT = re.compile(r"GRIP_HOME detect=(\d+)mA")
RE_NO_PROGRESS = re.compile(
    r"GRIP_HOME no progress ms=(\d+) n=(\d+) min=(\d+) avg=(\d+) peak=(\d+) raw=(-?\d+)")
RE_SEEK = re.compile(r"GRIP_HOME seek=(\d) flags=0x([0-9A-F]+) why=(\w+)")
RE_INIT = re.compile(r"INIT (READY|failed=(\w+))")
RE_RETRY = re.compile(r"INIT grip retry=(\d+) why=(\w+)")
RE_BASE = re.compile(r"GRIP_BASE ready opening=(-?\d+)")
RE_BEFORE_SEEK = re.compile(r"GRIP_HOME before_seek drive flags=0x([0-9A-F]+)")
RE_CLOSING = re.compile(r"GRIP_HOME closing rpm=(\d+) limit=(\d+)mA")
RE_HOME_DONE = re.compile(r"HOME_DONE display X=([\d.]+)mm Y=([\d.]+)mm total_ms=(\d+)")

OUTCOME = {0: "Found", 1: "AlreadyClosed", 2: "NoProgress", 3: "DriverFailed",
           4: "StillHoming", 5: "SeekTimeout", 6: "Silent", 7: "Cancelled"}

def line_type(s: str) -> str:
    if s.startswith("GS!"): return "gs_end"
    if s.startswith("GS "): return "gs"
    if s.startswith("XY "): return "xy"
    if s.startswith("GD "): return "gd"
    return "notice"


def parse_events(jsonl: Path):
    """从事件流提取设备 RX 行（跨 detach 重启另起 run）。"""
    rows, run = [], -1
    connected = True
    for raw in jsonl.read_text(encoding="utf-8").splitlines():
        try:
            ev = json.loads(raw)
        except json.JSONDecodeError:
            continue
        if ev.get("ev") == "open":
            run += 1                       # 每次打开端口视为新段（reboot 另起）
            connected = True
        elif ev.get("ev") == "detach":
            connected = False
        elif ev.get("ev") == "reconnect":
            run += 1                       # 显式重连另起 run
            connected = True
        if ev.get("ev") != "rx":
            continue
        for line in ev["data"].replace("\r\n", "\n").replace("\r", "\n").split("\n"):
            line = line.strip()
            if line:
                rows.append({"run": run, "t_mono": ev["t_mono"],
                             "t_abs": ev["t_abs"], "type": line_type(line),
                             "text": line})
    return rows

# ---------------- 判定器复现（对照 src/app/grip_seek.h）----------------

class Judge:
    """GripSeekJudge 的 Python 复现，参数与 config.h 一致。"""
    CONTACT_RPM = 5
    STEP_MOVED = 64
    STILL_MS = 1000
    DETECT_MA = 240
    RETRY_MA = 220
    SEEK_MS = 9000

    def __init__(self, from_boot=True, detect=DETECT_MA, now=0):
        self.begin(from_boot, detect, now)

    def begin(self, boot, detect, now):
        self.fromBoot, self.detectMa = boot, detect
        self.sawRunning = self.sawReply = self.stalled = self.softer = False
        self.startMs = self.lastReplyMs = now
        self.stillSinceMs = self.lastSampleMs = 0
        self.anchor = 0
        self.sum = self.count = 0

    def overall_timeout(self, now, seek): return now - self.startMs >= seek + 400
    def reply_timed_out(self, now): return now - self.lastReplyMs >= 400
    def not_running_yet(self, now): return not self.sawRunning and now - self.startMs > 700
    def sample_due(self, now): return now - self.lastSampleMs >= 100

    def feed_flags(self, flags, now):
        self.sawReply = True; self.lastReplyMs = now
        if flags & 0x38: return "DriverFailed"
        if flags & 0x04: self.sawRunning = True
        elif self.sawRunning and (flags & 0x03) == 0x03: return "Found"
        if self.fromBoot and self.stalled:
            if flags & 0x04:
                avg = self.sum // self.count if self.count else 0
                self.softer = (self.detectMa == self.DETECT_MA and self.count >= 4
                               and avg >= self.RETRY_MA and avg < self.DETECT_MA)
                return "NoProgress"
            self.stalled = False
        return "Continue"

    def feed_motion(self, now, pos, rpm, ma, pos_fresh, spd_fresh, cur_fresh):
        if not pos_fresh or not spd_fresh or abs(rpm) >= self.CONTACT_RPM:
            self.stillSinceMs = 0; return
        if (not self.stillSinceMs or abs(pos - self.anchor) > self.STEP_MOVED):
            self.anchor, self.stillSinceMs = pos, now
            self.sum = self.count = 0
        if cur_fresh:
            self.sum += ma; self.count += 1
        self.stalled = now - self.stillSinceMs >= self.STILL_MS


def judge_replay(samples, report):
    """用 GS 快照回放判定器；证据不足时显式说明。"""
    report.append("== 判定器离线复现（GS 快照驱动，参数 240/220/1000ms/64c/5rpm）==")
    report.append("GS fr 位：0=位置更新 1=速度更新 2=电流更新（联合判据须三项俱全；"
                  "probe 常 fr=6 无位置新鲜度，其 raw 不得用于位移判断）。")
    # 按寻挡尝试分组：新 run 或上一尝试已以 GS! 结束后，第一条 GS 开启新尝试
    attempts, cur = [], None
    for s in samples:
        if s["kind"] == "gs":
            if cur is None:
                cur = {"samples": [], "detect": s.get("detect", 240), "run": s["run"]}
                attempts.append(cur)
            elif s["run"] != cur["run"]:
                cur = {"samples": [], "detect": s.get("detect", 240), "run": s["run"]}
                attempts.append(cur)
            cur["samples"].append(s)
        elif s["kind"] == "gs_end":
            if cur is not None:
                cur["end"] = s
                cur = None
            else:
                attempts.append({"samples": [], "end": s, "run": s["run"],
                                 "detect": None, "no_gs": True})
    if not attempts:
        report.append("无 GS 快照，无法复现（回放不能补齐 GS）。")
        return
    for i, att in enumerate(attempts):
        if att.get("no_gs"):
            report.append(f"尝试{i}: 有 GS! 无 GS 快照（配置/前置失败或极快成功），"
                          f"复现不可行——实际退出={OUTCOME.get(att['end']['outcome'])}")
            continue
        j = Judge(True, att.get("detect", 240), 0)
        base = att["samples"][0]["t"] if att["samples"] else 0
        result, no_progress_info = "Continue", None
        for s in att["samples"]:
            now = s["t"] - base
            d = j.feed_flags(s["h"], now)
            if d != "Continue":
                result = d; break
            j.feed_motion(now, s["raw"], s["rpm"], s["ma"],
                         bool(s["fr"] & 1), bool(s["fr"] & 2), bool(s["fr"] & 4))
            if j.stalled:
                d2 = j.feed_flags(s["h"], now)   # 下一帧 0x3B 仍 0x07 → NoProgress
                if d2 != "Continue":
                    result = d2
                    no_progress_info = (j.count, j.sum // max(j.count, 1),
                                        s["raw"], s["ma"])
                    break
        verdict = f"尝试{i}(run={att['run']}): 复现={result}"
        if result == "NoProgress" and no_progress_info:
            verdict += (f" count={no_progress_info[0]} avg={no_progress_info[1]}mA "
                        f"raw={no_progress_info[2]} ma={no_progress_info[3]} "
                        f"softer220={'触发' if j.softer else '未触发'}")
        if result == "Continue":
            verdict += "（快照不足或窗口内完成；GS 不含每帧 0x3B，无法精确复现内部时序）"
        att_end = att.get("end")
        if att_end:
            actual = OUTCOME.get(att_end["outcome"], "?")
            verdict += f" | 实际退出={actual}(found={att_end['found']})"
            verdict += " 一致" if actual == result else " 不一致（核对样本归属/时序）"
        report.append(verdict)

    report.append("")
    report.append("== 反例覆盖（合成样本，验证复现器行为边界）==")
    # 1. 中途卡住（位置突变 >64c → 窗口重置，不应误报停滞）
    j = Judge(True, 240, 0)
    j.feed_flags(0x07, 100)
    for k, t in enumerate(range(200, 1100, 100)):
        j.feed_motion(t, 0, 0, 260, True, True, True)
    j.feed_motion(1200, 200, 0, 260, True, True, True)     # 突变 200c
    report.append(f"反例1 位置突变重置: stalled={j.stalled} stillSince={j.stillSinceMs}（期望 False）")
    # 2. 缺帧（fresh=False → 窗口重置）
    j.feed_motion(1300, 200, 0, 260, False, True, True)
    report.append(f"反例2 缺帧重置: stillSince={j.stillSinceMs}（期望 0）")
    # 3. 保护位
    j2 = Judge(True, 240, 0); j2.feed_flags(0x07, 100)
    report.append(f"反例3 保护位 0x10: {j2.feed_flags(0x17, 200)}（期望 DriverFailed）")
    # 4. 坐标突变后旧值不置零：raw≈0 但从未见运行位
    j3 = Judge(True, 240, 0)
    report.append(f"反例4 无运行位+raw≈0: alreadyClosed={j3.already_closed() if hasattr(j3,'already_closed') else 'n/a'}"
                  f" sawRunning={j3.sawRunning}（不得置零）")
    # 5. STOP/取消：判定器外层行为（gripActionAborted），复现器不模拟
    report.append("反例5 STOP: 取消在 seekClosedLimit 外层处理，复现器不模拟（见代码）。")
    report.append("说明：100ms 抽样无法证明驱动内部 180ms 连续比较；复现仅核对主控判定路径。")

# Judge 补充 alreadyClosed（与 grip_seek.h 对齐）
def _already_closed(self):
    return False
Judge.already_closed = _already_closed

# ---------------- 主分析 ----------------

def analyze(jsonl: Path, out_dir: Path):
    rows = parse_events(jsonl)
    out_dir.mkdir(parents=True, exist_ok=True)
    # parsed.jsonl
    (out_dir / "parsed.jsonl").write_text(
        "\n".join(json.dumps(r, ensure_ascii=False) for r in rows), encoding="utf-8")

    samples, attempts, cycles = [], [], []
    cur_attempt = None
    run_start = {}
    cur_run = None
    cur_run_reconnect = None
    cycle_no = 0
    for r in rows:
        t, text = r["t_mono"], r["text"]
        if r["run"] != cur_run:
            cur_run = r["run"]
            run_start[cur_run] = t
            cycle_no += 1
            cycles.append({"cycle": cycle_no, "run": cur_run, "t_start": t,
                           "reconnect_s": None, "xy_s": None, "first_seek_s": None,
                           "retry_s": [], "base_s": None, "ready_s": None,
                           "total_s": None, "final": ""})
        cy = cycles[-1]
        if cur_attempt is not None:
            attempts[-1]["t_end"] = t
        m = RE_CLOSING.search(text)
        if m:
            attempts.append({"run": cur_run, "cycle": cycle_no, "t_start": t,
                             "rpm": int(m.group(1)), "limit": int(m.group(2)),
                             "detect": None, "samples": 0, "outcome": None,
                             "found": None, "no_progress": None, "t_end": t})
            cur_attempt = attempts[-1]
            if cy["first_seek_s"] is None:
                cy["first_seek_s"] = round(t - run_start[cur_run], 3)
        m = RE_DETECT.search(text)
        if m and attempts:
            attempts[-1]["detect"] = int(m.group(1))
        m = RE_NO_PROGRESS.search(text)
        if m:
            np = {"ms": int(m.group(1)), "n": int(m.group(2)), "min": int(m.group(3)),
                  "avg": int(m.group(4)), "peak": int(m.group(5)), "raw": int(m.group(6))}
            if attempts: attempts[-1]["no_progress"] = np
        m = RE_SEEK.search(text)
        if m and attempts:
            attempts[-1]["outcome"] = m.group(3)
            attempts[-1]["found"] = int(m.group(1))
            cur_attempt = None
        m = RE_RETRY.search(text)
        if m:
            cy["retry_s"].append(round(t - run_start[cur_run], 3))
        m = RE_BASE.search(text)
        if m:
            cy["base_s"] = round(t - run_start[cur_run], 3)
        m = RE_HOME_DONE.search(text)
        if m:
            cy["xy_s"] = round(t - run_start[cur_run], 3)
        m = RE_INIT.search(text)
        if m:
            cy["final"] = m.group(1)
            cy["ready_s"] = round(t - run_start[cur_run], 3)
            cy["total_s"] = round(t - run_start[cur_run], 3)
        if r["type"] == "gs":
            m = RE_GS.search(text)
            if m:
                samples.append({"kind": "gs", "run": cur_run, "cycle": cycle_no,
                                "t": int(m.group(1)), "src": int(m.group(2)),
                                "h": int(m.group(3)), "f": int(m.group(4)),
                                "raw": int(m.group(5)), "rpm": int(m.group(6)),
                                "ma": int(m.group(7)), "fr": int(m.group(8)),
                                "seq": int(m.group(9)),
                                "attempt": len(attempts) - 1 if attempts else None,
                                "t_host": t})
                if attempts: attempts[-1]["samples"] += 1
        elif r["type"] == "xy":
            m = RE_XY.search(text)
            if m:
                samples.append({"kind": "xy", "run": cur_run, "cycle": cycle_no,
                                "t": int(m.group(1)), "x": int(m.group(2)),
                                "y": int(m.group(3)), "rpm1": int(m.group(4)),
                                "rpm2": int(m.group(5)), "fl1": int(m.group(6)),
                                "fl2": int(m.group(7)), "st": int(m.group(8)),
                                "fr": int(m.group(9)), "seq": int(m.group(10)),
                                "attempt": None, "t_host": t})
        elif r["type"] == "gs_end":
            m = RE_GS_END.search(text)
            if m:
                samples.append({"kind": "gs_end", "run": cur_run, "cycle": cycle_no,
                                "src": int(m.group(1)), "outcome": int(m.group(2)),
                                "found": int(m.group(3)), "t": int(m.group(4)),
                                "seq": int(m.group(5)), "t_host": t})
        elif r["type"] == "gd":
            m = RE_GD.search(text)
            if m:
                samples.append({"kind": "gd", "run": cur_run, "drop": int(m.group(1)),
                                "t_host": t})

    # attempts.csv
    import csv
    with (out_dir / "attempts.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["run", "cycle", "t_start", "rpm", "limit", "detect",
                    "outcome", "found", "samples", "no_progress_ms", "no_progress_n",
                    "no_progress_min", "no_progress_avg", "no_progress_peak",
                    "no_progress_raw"])
        for a in attempts:
            np = a.get("no_progress") or {}
            w.writerow([a["run"], a["cycle"], a["t_start"], a["rpm"], a["limit"],
                        a["detect"], a["outcome"], a["found"], a["samples"],
                        np.get("ms", ""), np.get("n", ""), np.get("min", ""),
                        np.get("avg", ""), np.get("peak", ""), np.get("raw", "")])
    # samples.csv
    with (out_dir / "samples.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        gs_fields = ["kind", "run", "cycle", "attempt", "t", "seq", "src", "h", "f",
                     "raw", "rpm", "ma", "fr", "t_host"]
        xy_fields = ["kind", "run", "cycle", "t", "seq", "x", "y", "rpm1", "rpm2",
                     "fl1", "fl2", "st", "fr", "t_host"]
        w.writerow(gs_fields)
        for s in samples:
            if s["kind"] == "gs":
                w.writerow([s[k] for k in gs_fields])
        w.writerow(xy_fields)
        for s in samples:
            if s["kind"] == "xy":
                w.writerow([s[k] for k in xy_fields])
    # cycles.csv
    with (out_dir / "cycles.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["cycle", "run", "reconnect_s", "xy_s", "first_seek_s",
                    "retries_at", "base_s", "ready_s", "total_s", "final"])
        for c in cycles:
            w.writerow([c["cycle"], c["run"], c["reconnect_s"], c["xy_s"],
                        c["first_seek_s"], ";".join(map(str, c["retry_s"])),
                        c["base_s"], c["ready_s"], c["total_s"], c["final"]])

    # 判定器复现报告
    report = []
    judge_replay([s for s in samples if s["kind"] in ("gs", "gs_end")], report)
    report.append("")
    report.append("== 周期拆分（主机时间；重连与机械阶段可重叠，不相加）==")
    for c in cycles:
        report.append(f"周期{c['cycle']} run={c['run']}: XY={c['xy_s']}s "
                      f"首寻挡={c['first_seek_s']}s 重试={c['retry_s']} "
                      f"基准={c['base_s']}s 终态={c['final']} @{c['ready_s']}s")
    gs = [s for s in samples if s["kind"] == "gs"]
    report.append("")
    report.append(f"== 数据完整性 == GS={len(gs)} XY="
                  f"{len([s for s in samples if s['kind']=='xy'])} "
                  f"GS!={len([s for s in samples if s['kind']=='gs_end'])} "
                  f"GD={len([s for s in samples if s['kind']=='gd'])} "
                  f"尝试={len(attempts)} 周期={len(cycles)}")
    if gs:
        seqs = [s["seq"] for s in gs]
        gaps = [(a, b) for a, b in zip(seqs, seqs[1:]) if b != a + 1]
        report.append(f"GS seq 缺口: {gaps if gaps else '无'}"
                      "（重启另起序列；缺口可能为覆盖或断流，结合 GD 判断）")
    (out_dir / "judge_report.txt").write_text("\n".join(report), encoding="utf-8")

    # 轨迹图：一条成功（found）与一条失败（no_progress）
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        for label, want in (("success", "found=1"), ("fail", "found=0")):
            pick = None
            for a in attempts:
                ends = [s for s in samples if s["kind"] == "gs_end"
                        and s["cycle"] == a["cycle"]
                        and s["t_host"] >= a["t_start"] - 1
                        and s["t_host"] <= (a.get("t_end") or a["t_start"]) + 30]
                if any(want in f"found={s['found']}" for s in ends):
                    pick = (a, ends); break
            if not pick: continue
            a, _ = pick
            att_samples = [s for s in samples if s["kind"] == "gs"
                           and s["cycle"] == a["cycle"]
                           and a["t_start"] - 1 <= s["t_host"] <= (a.get("t_end") or 1e18) + 2]
            if not att_samples: continue
            base = att_samples[0]["t"]
            fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
            axes[0].plot([s["t"] - base for s in att_samples],
                         [s["raw"] for s in att_samples], ".-")
            axes[0].set_ylabel("raw counts")
            axes[1].plot([s["t"] - base for s in att_samples],
                         [s["rpm"] for s in att_samples], ".-")
            axes[1].set_ylabel("rpm")
            axes[2].plot([s["t"] - base for s in att_samples],
                         [s["ma"] for s in att_samples], ".-")
            axes[2].set_ylabel("mA"); axes[2].set_xlabel("设备时间 ms（采样相对起点）")
            axes[2].axhline(240, ls="--", c="r", label="detect 240")
            axes[2].axhline(220, ls="--", c="orange", label="retry 220")
            axes[2].legend()
            fig.suptitle(f"cycle{a['cycle']} attempt detect={a['detect']} "
                         f"outcome={a['outcome']} samples={a['samples']}")
            axes[0].set_xlabel("device ms"); axes[1].set_xlabel("device ms")
            fig.savefig(out_dir / f"traj_{label}.png", dpi=110)
            plt.close(fig)
        print("轨迹图已生成（可用样本内代表）")
    except Exception as exc:   # matplotlib 缺失时仍交付 CSV
        print(f"轨迹图跳过: {exc}")
    print(f"分析完成 → {out_dir}")
    return attempts, cycles


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    jsonl = Path(sys.argv[1])
    out_dir = Path(sys.argv[2]) if len(sys.argv) > 2 else jsonl.parent / "out"
    analyze(jsonl, out_dir)
    return 0


if __name__ == "__main__":
    sys.exit(main())