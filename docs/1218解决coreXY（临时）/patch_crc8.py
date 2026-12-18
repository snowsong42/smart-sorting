from pathlib import Path

p = Path(r"D:\EE\project\stm32h750\release\docs\1218解决coreXY（临时）\crc8_offline.py")
t = p.read_text(encoding="utf-8")
# The firmware-side receive filter model only applies to reply frames (host sends requests).
old = """err_rows = []
for name, data, src in BASES:
    for kind in ("fixed", "crc8"):"""
new = """err_rows = []
for name, data, src in REPS:
    for kind in ("fixed", "crc8"):"""
assert old in t
t = t.replace(old, new, 1)
old2 = """stream_rows = []
for name, data, src in BASES:
    for kind, mk in (("fixed_0x6B", fixed_frame), ("crc8", crc8_frame)):"""
new2 = """stream_rows = []
for name, data, src in REPS:
    for kind, mk in (("fixed_0x6B", fixed_frame), ("crc8", crc8_frame)):"""
assert old2 in t
t = t.replace(old2, new2, 1)
# Note in vectors basis that requests are host->drive (no receive filter), replies have the receiver model.
old3 = '    "basis": "manual 7.1 P109-110 table; " + src,'
new3 = '    "basis": "manual 7.1 P109-110 table; " + src + ("; receive filter model applies to replies only" if name.startswith("rep_") else "; request frame (host->drive)"),'
assert old3 in t
t = t.replace(old3, new3, 1)
p.write_text(t, encoding="utf-8")
print("patched crc8_offline.py: receiver-model tests now use reply frames only")
