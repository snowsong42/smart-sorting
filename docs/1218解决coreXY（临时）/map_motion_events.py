import csv, datetime
from pathlib import Path

ROOT = Path(r"D:\EE\project\stm32h750\release\docs\1218解决coreXY（临时）\trials\motion")
M = list(csv.DictReader(open(ROOT / 'motion.csv', encoding='utf-8-sig')))
T = list(csv.DictReader(open(ROOT / 'transit.csv', encoding='utf-8-sig')))


def ts(s):
    return datetime.datetime.strptime(s, "%Y-%m-%dT%H:%M:%S.%f").timestamp()


events = [
    ("MOVE_REJECT M2 0xA2", "2026-12-18T19:37:23.977"),
    ("MOVE_NO_ACK/MOVE_DONE_NO_ACK M2", "2026-12-18T19:38:24.739"),
    ("MOVE_NO_ACK/MOVE_DONE_NO_ACK M2", "2026-12-18T19:39:02.544"),
    ("MOVE_NO_ACK/MOVE_DONE_NO_ACK M2", "2026-12-18T19:39:56.104"),
    ("MOVE_REJECT M2 0x82", "2026-12-18T19:40:01.606"),
    ("MOVE_NO_ACK/MOVE_DONE_NO_ACK M2", "2026-12-18T19:40:16.785"),
    ("MOVE_REJECT M2 0xE2 (motion then completed)", "2026-12-18T19:40:41.950"),
]

for name, et in events:
    e = ts(et)
    hit = None
    for r in M:
        st = ts(r['wall_time']) - (int(r['duration_ms']) + 350) / 1000.0
        en = ts(r['wall_time']) + 0.2
        if st - 1.0 <= e <= en:
            hit = ('MOTION', r['group'], r['direction'], r['round'], r['target_x10'], r['target_y10'],
                   r['duration_ms'], r['note'])
            break
    if not hit:
        for r in T:
            st = ts(r['wall_time']) - (int(r['duration_ms']) + 350) / 1000.0
            en = ts(r['wall_time']) + 0.2
            if st - 1.0 <= e <= en:
                hit = ('TRANSIT', r['group'], r['from_point'], r['to_point'], r['seg'],
                       r['target_x10'], r['target_y10'], r['duration_ms'], r['note'])
                break
    print(name, et, '->', hit)
