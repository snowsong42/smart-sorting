import sys, time, csv, pathlib
HERE = r'D:\EE\project\stm32h750\release\docs\1218解决coreXY（临时）'
sys.path.insert(0, HERE)
import exp_runner as e

r = e.Runner('static', 'static')
st = r.sample_status('resume', note='after_recover')
print('state:', st.get('init'), st.get('state'), st.get('fault'), st.get('cal'),
      st.get('x10'), st.get('y10'), 'm1', st.get('m1_flags'), 'm2', st.get('m2_flags'))
r.check_abort(st)
if st.get('cal') != 1:
    raise SystemExit('not calibrated; stop')
r.transit('center', 150, 1000, group='static-r3', to_name='xsmall')
f = open(r.outdir / 'static.csv', 'a', encoding='utf-8-sig', newline='')
w = csv.writer(f)
t0 = time.monotonic()
seq = 0
while time.monotonic() - t0 < 20.0:
    tq = time.monotonic()
    s = r.sample_status('static-r3-xsmall', note='20s')
    seq += 1
    ok = s['ok']
    w.writerow([e.wall(), 3, 'xsmall', seq, 1 if ok else 0, s['latency_ms'],
                s.get('x10', 'NA'), s.get('y10', 'NA'), s.get('fault', 'NA'),
                s.get('state', 'NA'), s.get('moving', 'NA'), s.get('m1_flags', 'NA'),
                s.get('m1_rpm', 'NA'), s.get('m2_flags', 'NA'), s.get('m2_rpm', 'NA'),
                s.get('omega_state', 'NA'), 'after_recover'])
    f.flush()
    if ok:
        r.check_abort(s)
    target = tq + 1.9
    while time.monotonic() < target:
        r.c.read_lines(0.02)
f.close()
print('resume r3 xsmall done: samples=%d' % seq)
r.close()
