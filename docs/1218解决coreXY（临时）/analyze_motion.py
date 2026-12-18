import csv, statistics, collections
from pathlib import Path

ROOT = Path(r"D:\EE\project\stm32h750\release\docs\1218解决coreXY（临时）\trials")
out = []


def load(name, fn):
    p = ROOT / name / fn
    if not p.exists():
        return []
    return list(csv.DictReader(open(p, encoding='utf-8-sig')))


for name in ('motion-attempt1', 'motion'):
    mot = load(name, 'motion.csv')
    tr = load(name, 'transit.csv')
    q = load(name, 'queries.csv')
    print('=====', name, 'moves', len(mot), 'transits', len(tr), 'queries', len(q))
    if mot:
        by = collections.defaultdict(list)
        for r in mot:
            by[(r['group'], r['direction'])].append(r)
        for k in sorted(by):
            g = by[k]
            ok = [r for r in g if r['arrived'] == '1']
            durs = [float(r['duration_ms']) for r in ok]
            devs = [abs(int(r['dev_x10'])) for r in ok]
            drifts = [abs(int(r['normal_drift_x10'])) for r in ok]
            retries = sum(int((r['note'] or '0').replace('retries=', '') or 0) for r in g)
            faults = sum(1 for r in ok if r['fault'] not in ('0', 'NA'))
            print(' ', k, 'segments', len(g), 'arrived', len(ok),
                  'dur_ms med/max', (round(statistics.median(durs)), max(durs)) if durs else None,
                  'dev_max', max(devs) if devs else None,
                  'drift_max', max(drifts) if drifts else None,
                  'retries', retries, 'faults', faults)
    if tr:
        for r in tr:
            if r['arrived'] != '1':
                print('  TRANSIT FAIL', r)
    nz = 0
    for r in q:
        if r['complete'] != '1':
            print('  QUERY INCOMPLETE', r['wall_time'], r['label'], r['latency_ms'])
    print('  query complete/timeouts:', sum(1 for r in q if r['complete'] == '1'),
          sum(1 for r in q if r['complete'] == '0'))

# raw log anomalies for both motion attempts
for name in ('motion-attempt1', 'motion'):
    p = ROOT / name / 'raw.log'
    if not p.exists():
        continue
    print('===== raw anomalies', name)
    import re
    counts = collections.Counter()
    for line in open(p, encoding='utf-8'):
        for pat in ('MOVE_REJECT', 'MOVE_ABORTED', 'MOVE_NO_ACK', 'MOVE_DONE_NO_ACK',
                    'MOVE_NOT_SENT', 'STALL', 'POS_FRAME_REJECT', 'POS_REFERENCE_LOST',
                    'FAULT=', 'ERR '):
            if pat in line:
                counts[pat] += 1
    print('  counts:', dict(counts))
    for line in open(p, encoding='utf-8'):
        if ('STALL' in line or 'MOVE_REJECT' in line or 'POS_FRAME_REJECT' in line or
                'MOVE_NO_ACK' in line or 'ABORT' in line or 'MOVE_NOT_SENT' in line or
                'MOVE_ABORTED' in line):
            print('   ', line.strip()[:200])
