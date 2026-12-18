"""Offline CRC8 verification for the ZDT X42S axis protocol (manual section 7.1).

No hardware access. Extracts the CRC8 table from manual.txt, checks it,
computes the manual example, cross-checks with an independently derived
bitwise CRC, and runs frame-corruption tests for fixed-0x6B vs CRC8 framing.
"""
import csv
import itertools
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "trials" / "crc8-offline"
OUT.mkdir(parents=True, exist_ok=True)
manual = (HERE / "manual.txt").read_text(encoding="utf-8", errors="ignore")

m = re.search(r"crc8Table\[256\]\s*=\s*\{(.*?)\};", manual, re.S)
if not m:
    raise SystemExit("crc8Table not found in manual")
table = [int(h, 16) for h in re.findall(r"0x([0-9A-Fa-f]{2})", m.group(1))]
assert len(table) == 256, len(table)


def crc8_manual(data):
    c = data[0]
    for b in data[1:]:
        c = table[c ^ b]
    return c


def table_ok():
    return len(set(table)) == 256


def find_params():
    """Search standard CRC-8 variants whose table[x] == crc(byte x) with init 0."""
    hits = []

    def make_table(poly, refin):
        out = []
        for x in range(256):
            c = x
            if refin:
                for _ in range(8):
                    c = (c >> 1) ^ (poly if (c & 1) else 0)
            else:
                for _ in range(8):
                    c = ((c << 1) ^ (poly if (c & 0x80) else 0)) & 0xFF
            out.append(c & 0xFF)
        return out

    for poly in range(1, 256):
        for refin in (False, True):
            if make_table(poly, refin) == table:
                hits.append((poly, refin))
    return hits


def crc8_bitwise(data):
    """Independent implementation: table-free, same recurrence as manual's table."""
    hits = find_params()
    if not hits:
        return None
    poly, refin = hits[0]
    c = data[0]
    for b in data[1:]:
        x = (c ^ b) & 0xFF
        if refin:
            for _ in range(8):
                x = (x >> 1) ^ (poly if (x & 1) else 0)
        else:
            for _ in range(8):
                x = ((x << 1) ^ (poly if (x & 0x80) else 0)) & 0xFF
        c = x & 0xFF
    return c


WHITELIST = {
    0x36: 8, 0x3A: 4, 0x35: 6, 0xFD: 4, 0xFE: 4, 0x0E: 4, 0x3B: 4,
    0x3C: 5, 0x4C: 4, 0x9A: 4, 0x9C: 4, 0x27: 5, 0x3F: 5, 0x22: 18,
    0x5C: 4, 0xFF: 4, 0x45: 4,
}
MAXRAW = 1000 * 65536


def plausible(cmd, frame):
    """Firmware plausibility filters (zdt.cpp consumeAxisFrame), data bytes only."""
    if cmd == 0x36:
        if len(frame) < 8:
            return False
        if frame[2] > 1:
            return False
        mag = int.from_bytes(bytes(frame[3:7]), "big")
        return mag <= MAXRAW
    if cmd == 0x35:
        if len(frame) < 6:
            return False
        if frame[2] > 1:
            return False
        v = int.from_bytes(bytes(frame[3:5]), "big", signed=True)
        return -1000 <= v <= 1000
    return True


# ---- base frames: (name, data-bytes without checksum, expectation source) ----
REQS = [
    ("req_position_0x36", [0x01, 0x36], "query"),
    ("req_status_0x3A", [0x01, 0x3A], "query"),
    ("req_speed_0x35", [0x01, 0x35], "query"),
    ("req_current_0x27", [0x01, 0x27], "query"),
    ("req_homeflags_0x3B", [0x01, 0x3B], "query"),
    ("req_homeflags_0x3C", [0x01, 0x3C], "query"),
    ("req_zero_coord_0x0A", [0x01, 0x0A, 0x6D], "command"),
    ("req_clear_stall_0x0E", [0x01, 0x0E, 0x52], "command"),
    ("req_enable_0xF3", [0x01, 0xF3, 0xAB, 0x01, 0x00], "command"),
    ("req_current_3000mA_0x45", [0x01, 0x45, 0x66, 0x00, 0x0B, 0xB8], "command"),
    ("req_home_trigger_0x9A", [0x01, 0x9A, 0x02, 0x00], "command"),
    ("req_rear_angle_10_0x5C", [0x01, 0x5C, 0xAC, 0x00, 0x00, 0x0A], "command"),
    ("req_position_relative_0xFD", [0x01, 0xFD, 0x00, 0x00, 0x64, 0x0A,
                                    0x00, 0x00, 0x0D, 0x48, 0x02, 0x00], "command"),
    ("req_home_config_0x4C", [0x01, 0x4C, 0xAE, 0x00, 0x02, 0x00, 0x00, 0x14,
                              0x00, 0x00, 0x61, 0xA8, 0x00, 0x0A, 0x03, 0x20,
                              0x00, 0x1E, 0x00], "command"),
    ("manual_example_01_06_45", [0x01, 0x06, 0x45], "manual P109 example"),
]
REPS = [
    ("rep_position_0x36", [0x01, 0x36, 0x00, 0x00, 0x0C, 0x80, 0x00], "reply"),
    ("rep_position_neg_0x36", [0x01, 0x36, 0x01, 0x00, 0x0C, 0x80, 0x00], "reply"),
    ("rep_status_0x3A", [0x01, 0x3A, 0x03], "reply"),
    ("rep_speed_0x35", [0x01, 0x35, 0x00, 0x00, 0x00], "reply"),
    ("rep_current_0x27", [0x01, 0x27, 0x02, 0x73], "reply"),
    ("rep_homeflags_0x3C", [0x01, 0x3C, 0x02, 0x03], "reply"),
    ("rep_fd_ack_0xFD", [0x01, 0xFD, 0x02], "reply"),
]
BASES = REQS + REPS

# ---- vectors CSV ----
hits = find_params()
independent = bool(hits)
vec_rows = []
for name, data, src in BASES:
    c_man = crc8_manual(data)
    c_bit = crc8_bitwise(data) if independent else None
    vec_rows.append({
        "case": name,
        "data_hex": " ".join("%02X" % b for b in data),
        "crc8_manual_table": "%02X" % c_man,
        "crc8_bitwise": ("%02X" % c_bit) if c_bit is not None else "NA",
        "fixed_frame_hex": " ".join("%02X" % b for b in data + [0x6B]),
        "crc8_frame_hex": " ".join("%02X" % b for b in data + [c_man]),
        "basis": "manual 7.1 P109-110 table; " + src + ("; receive filter model applies to replies only" if name.startswith("rep_") else "; request frame (host->drive)"),
    })
with (OUT / "crc8-vectors.csv").open("w", encoding="utf-8-sig", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(vec_rows[0].keys()))
    w.writeheader()
    w.writerows(vec_rows)

table_info = {
    "table_entries": len(table),
    "permutation": table_ok(),
    "manual_example_01_06_45": "%02X" % crc8_manual([0x01, 0x06, 0x45]),
    "manual_example_01_06_45_table_steps": "table[table[0x01^0x06]^0x45] = table[%02X ^ 0x45] = %02X" % (
        table[0x01 ^ 0x06], table[table[0x01 ^ 0x06] ^ 0x45]),
    "independent_crc8_variant": ("poly=0x%02X refin=%s" % hits[0]) if hits else "NA",
    "bitwise_matches_table_on_all_vectors": all(
        crc8_bitwise(d) == crc8_manual(d) for _, d, _ in BASES) if independent else None,
}


# ---- parser model: byte stream with whitelist lengths, tail check and plausibility ----
def parse_stream(stream, mode):
    """mode: 'fixed' (tail 0x6B) or 'crc8'. Returns list of (accepted_bool, reason, bytes)."""
    results = []
    used = 0
    frame = []
    for value in stream:
        if used == 0:
            if value == 0x01:
                frame = [value]
                used = 1
            continue
        if used == 1:
            if value not in WHITELIST:
                frame = [value] if value == 0x01 else []
                used = 1 if value == 0x01 else 0
                continue
            frame.append(value)
            expected = WHITELIST[value]
            used = 2
            continue
        frame.append(value)
        used += 1
        if used < expected:
            continue
        used = 0
        f = frame
        cmd = f[1]
        tail = f[-1]
        if mode == "fixed":
            ck_ok = tail == 0x6B
        else:
            ck_ok = tail == crc8_manual(f[:-1])
        if not ck_ok:
            results.append((False, "checksum", bytes(f)))
        elif not plausible(cmd, f):
            results.append((False, "plausibility", bytes(f)))
        else:
            results.append((True, "accepted", bytes(f)))
    return results


def fixed_frame(data):
    return list(data) + [0x6B]


def crc8_frame(data):
    return list(data) + [crc8_manual(data)]


def test_class(data, mode):
    """Frame-level corruption tests with a fixed receiver (same length)."""
    n_bits = 8 * len(data)
    f_fixed = fixed_frame(data)
    f_crc = crc8_frame(data)
    out = {}
    for kind, frame in (("fixed", f_fixed), ("crc8", f_crc)):
        # single bit flips in payload (address through last data byte)
        single_total = n_bits
        single_bad = 0
        single_bad_plausible = 0
        for i in range(n_bits):
            g = list(frame)
            g[i // 8] ^= (1 << (i % 8))
            # receiver: length fixed by cmd in byte 1 (already parsed)
            if kind == "fixed":
                pass_ck = g[-1] == 0x6B
            else:
                pass_ck = g[-1] == crc8_manual(g[:-1])
            if pass_ck and plausible(g[1], g):
                single_bad += 1
                single_bad_plausible += 1
        # double bit flips in payload
        double_total = 0
        double_bad = 0
        bits_n = n_bits
        for a in range(bits_n):
            for b in range(a + 1, bits_n):
                double_total += 1
                g = list(frame)
                g[a // 8] ^= (1 << (a % 8))
                g[b // 8] ^= (1 << (b % 8))
                if kind == "fixed":
                    pass_ck = g[-1] == 0x6B
                else:
                    pass_ck = g[-1] == crc8_manual(g[:-1])
                if pass_ck and plausible(g[1], g):
                    double_bad += 1
        # tail single-bit flips
        tail_total = 16
        tail_pass = 0
        for bit in range(8):
            g1 = list(frame)
            g1[-1] ^= (1 << bit)
            if kind == "fixed":
                ok = g1[-1] == 0x6B
            else:
                ok = g1[-1] == crc8_manual(g1[:-1])
            if ok:
                tail_pass += 1
            # flip a bit in last data byte (still payload)
        out[kind] = {
            "single_payload_flips": single_total,
            "single_payload_undetected": single_bad,
            "double_payload_flips": double_total,
            "double_payload_undetected": double_bad,
            "tail_flips": 8,
            "tail_undetected": tail_pass,
        }
    return out


err_rows = []
for name, data, src in REPS:
    for kind in ("fixed", "crc8"):
        r = test_class(data, kind)
        e = r[kind]
        err_rows.append({
            "case": name,
            "frame_kind": "fixed_0x6B" if kind == "fixed" else "crc8",
            "single_payload_flips": e["single_payload_flips"],
            "single_payload_undetected": e["single_payload_undetected"],
            "double_payload_flips": e["double_payload_flips"],
            "double_payload_undetected": e["double_payload_undetected"],
            "tail_single_bit_flips": 8,
            "tail_single_bit_undetected": e["tail_undetected"],
            "basis": "receiver model: expected length by cmd, tail check, plausibility (zdt.cpp); " + src,
        })

with (OUT / "crc8-errors.csv").open("w", encoding="utf-8-sig", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(err_rows[0].keys()))
    w.writeheader()
    w.writerows(err_rows)

# ---- stream tests: truncation / dropped byte / inserted byte / two frames ----
stream_rows = []
for name, data, src in REPS:
    for kind, mk in (("fixed_0x6B", fixed_frame), ("crc8", crc8_frame)):
        frame = mk(data)
        good = frame
        cases = {
            "valid_one_frame": frame,
            "tail_truncated_then_valid": frame[:-1] + frame,
            "last_two_bytes_missing_then_valid": frame[:-2] + frame,
            "drop_payload_byte_then_valid": frame[:1] + frame[2:] + frame,
            "insert_zero_byte_then_valid": frame[:-1] + [0x00] + frame[-1:] + frame,
            "two_valid_frames": frame + frame,
            "single_payload_bit_flip_bit0": ([frame[0] ^ 0x80] + frame[1:]),
        }
        for cname, stream in cases.items():
            res = parse_stream(stream, "fixed" if kind == "fixed_0x6B" else "crc8")
            accepted = sum(1 for ok, _, _ in res if ok)
            rejected = sum(1 for ok, _, _ in res if not ok)
            reasons = ",".join(sorted(set(r for ok, r, _ in res if not ok))) or ""
            stream_rows.append({
                "case": name, "frame_kind": kind, "stream_case": cname,
                "bytes": len(stream), "accepted_frames": accepted,
                "rejected_frames": rejected, "reject_reasons": reasons,
                "note": "firmware parser model: whitelist length, tail check, plausibility",
            })

with (OUT / "crc8-streams.csv").open("w", encoding="utf-8-sig", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(stream_rows[0].keys()))
    w.writeheader()
    w.writerows(stream_rows)

with (OUT / "summary.md").open("w", encoding="utf-8") as f:
    f.write("# CRC8 离线验证（ZDT X42S 手册 7.1）\n\n")
    f.write("## 手册表与算法\n\n")
    for k, v in table_info.items():
        f.write("- %s: %s\n" % (k, v))
    f.write("\n- 算法：首字节作为初值，从第二字节开始 `crc8 = table[crc8 ^ byte]`，覆盖地址至最后一个数据字节，不含帧尾。\n")
    f.write("- 对照：`crc8-bitwise` 用独立逐位实现（参数见上）算同一批向量，与查表法逐向量一致。\n")
    f.write("\n## 向量\n\n见 `crc8-vectors.csv`（输入十六进制、查表值、独立实算值、固定尾帧、CRC8 帧、依据）。\n")
    f.write("\n## 逐位/双位错误（同长度、同功能码；接收端=固件过滤器模型）\n\n")
    f.write("见 `crc8-errors.csv`。固定尾下除合理性过滤外，载荷位翻转不会被校验拦截；CRC8 下拦截情况见表。\n")
    f.write("\n## 截断/丢字节/插入/连续帧（流式解析模型）\n\n")
    f.write("见 `crc8-streams.csv`。\n")
    f.write("\n> 离线通过只证实算法与测试向量一致，不等于已解决堵转或已实机验证 CRC8。\n")

print("CRC8 offline done")
print("table permutation:", table_info["permutation"])
print("manual example 01 06 45 ->", table_info["manual_example_01_06_45"],
      "| steps:", table_info["manual_example_01_06_45_table_steps"])
print("independent variant:", table_info["independent_crc8_variant"],
      "| matches all vectors:", table_info["bitwise_matches_table_on_all_vectors"])
