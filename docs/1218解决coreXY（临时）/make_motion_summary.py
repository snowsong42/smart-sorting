import csv, statistics, collections
from pathlib import Path

ROOT = Path(r"D:\EE\project\stm32h750\release\docs\1218解决coreXY（临时）\trials")

# ---------- motion summary ----------
mot = list(csv.DictReader(open(ROOT / 'motion' / 'motion.csv', encoding='utf-8-sig')))
tr = list(csv.DictReader(open(ROOT / 'motion' / 'transit.csv', encoding='utf-8-sig')))
by = collections.defaultdict(list)
for r in mot:
    by[(r['group'], r['direction'])].append(r)
rows = []
for (group, direction), g in sorted(by.items()):
    ok = [r for r in g if r['arrived'] == '1']
    durs = sorted(float(r['duration_ms']) for r in ok)
    devs = [abs(int(r['dev_x10'])) for r in ok] + [abs(int(r['dev_y10'])) for r in ok]
    drifts = [abs(int(r['normal_drift_x10'])) for r in ok]
    retries = sum(int((r['note'] or '').replace('retries=', '') or 0) for r in g)
    rows.append({
        'point': g[0]['point'], 'axis': direction[-1], 'direction': direction[:-1] or '0',
        'segments': len(g), 'arrived': len(ok), 'failed': len(g) - len(ok),
        'duration_ms_median': round(statistics.median(durs), 1) if durs else 'NA',
        'duration_ms_max': max(durs) if durs else 'NA',
        'endpoint_dev_tenths_max': max(devs) if devs else 'NA',
        'normal_drift_tenths_max': max(drifts) if drifts else 'NA',
        'retries': retries,
        'fault_reports': sum(1 for r in ok if r['fault'] not in ('0', 'NA')),
    })
with (ROOT / 'motion' / 'motion-summary.csv').open('w', encoding='utf-8-sig', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
    w.writeheader()
    w.writerows(rows)
for r in rows:
    print(r)
print('moves total', len(mot), 'arrived', sum(1 for r in mot if r['arrived'] == '1'))
print('transits', len(tr), 'failed', sum(1 for r in tr if r['arrived'] != '1'))
print('transit retries', sum(int((r['note'] or '').replace('retries=', '') or 0) for r in tr))
