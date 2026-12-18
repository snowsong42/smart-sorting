import csv, statistics, collections
from datetime import datetime
from pathlib import Path

HERE = Path(r"D:\EE\project\stm32h750\release\docs\1218解决coreXY（临时）\trials\static")
rows = list(csv.DictReader(open(HERE / 'static.csv', encoding='utf-8-sig')))
T1 = datetime(2026, 12, 18, 19, 17, 10)
T2 = datetime(2026, 12, 18, 19, 18, 0)
T3 = datetime(2026, 12, 18, 19, 29, 0)
T4 = datetime(2026, 12, 18, 19, 34, 0)
def tp(s):
    return datetime.strptime(s, "%Y-%m-%dT%H:%M:%S.%f")
a1 = [r for r in rows if tp(r['wall_time']) < T1]
a2 = [r for r in rows if T2 <= tp(r['wall_time']) < T3]
a3 = [r for r in rows if tp(r['wall_time']) >= T4]
print('rows: total', len(rows), '| attempt1', len(a1), '| attempt2', len(a2), '| resumed', len(a3))

def stats(rs, name):
    print('\n==', name, '==')
    by = collections.OrderedDict()
    for r in rs:
        by.setdefault((r['round'], r['point']), []).append(r)
    out = []
    for k in sorted(by, key=lambda x: (int(x[0]), x[1])):
        g = by[k]
        comp = [r for r in g if r['complete'] == '1']
        xs = [int(r['x10']) for r in comp]
        ys = [int(r['y10']) for r in comp]
        nz = sum(1 for r in comp if r['m1_rpm'] != '0' or r['m2_rpm'] != '0')
        faults = sum(1 for r in comp if r['fault'] not in ('0',))
        states = collections.Counter(r['state'] for r in comp)
        row = (k, len(g), len(comp), (min(xs), max(xs)), (min(ys), max(ys)), nz, faults, dict(states))
        out.append(row)
        print(k, 'samples', len(g), 'complete', len(comp), 'x', (min(xs), max(xs)),
              'y', (min(ys), max(ys)), 'nz_rpm', nz, 'fault', faults, 'state', dict(states))
    return out

s1 = stats(a1, 'attempt1 (19:15:10-19:17:01)')
s2 = stats(a2, 'attempt2 (19:18:23-19:28:58)')
s3 = stats(a3, 'resumed after recover (19:34:43-)')

# write summary csv for attempt2+resumed
with (HERE / 'static-summary.csv').open('w', encoding='utf-8-sig', newline='') as f:
    w = csv.writer(f)
    w.writerow(['set', 'round', 'point', 'samples', 'complete', 'timeouts',
                'x10_min', 'x10_max', 'y10_min', 'y10_max', 'nonzero_rpm', 'fault_reports', 'states'])
    for name, data in (('attempt1-partial', s1), ('attempt2', s2), ('resumed', s3)):
        for (rnd, point), n, comp, xr, yr, nz, fl, st in data:
            w.writerow([name, rnd, point, n, comp, n - comp, xr[0], xr[1], yr[0], yr[1],
                        nz, fl, ' '.join('%s:%d' % kv for kv in sorted(st.items()))])

# overall static counts (attempt2 + resumed = 3 full rounds)
full = a2 + a3
print('\nattempt2+resumed samples:', len(full),
      'complete:', sum(1 for r in full if r['complete'] == '1'),
      'incomplete:', sum(1 for r in full if r['complete'] == '0'))
print('by point:')
byp = collections.defaultdict(list)
for r in full:
    byp[r['point']].append(r)
for p in ('center', 'xsmall', 'xlarge', 'ysmall', 'ylarge'):
    g = byp[p]
    comp = [r for r in g if r['complete'] == '1']
    xs = [int(r['x10']) for r in comp]
    ys = [int(r['y10']) for r in comp]
    print(p, 'samples', len(g), 'complete', len(comp),
          'x', (min(xs), max(xs)) if xs else None, 'y', (min(ys), max(ys)) if ys else None,
          'faults', sum(1 for r in comp if r['fault'] != '0'))
