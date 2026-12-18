import sys, time, pathlib
HERE = r'D:\EE\project\stm32h750\release\docs\1218解决coreXY（临时）'
sys.path.insert(0, HERE)
import exp_runner as e

c = e.Console(pathlib.Path(HERE) / 'trials' / 'static')
c.send('recover')
lines = []
end = time.monotonic() + 8
while time.monotonic() < end:
    lines += c.read_lines(0.05)
    if any(('RECOVERED' in l) or ('ERR recover' in l) or ('ERR feedback' in l) for l in lines):
        break
print('\n'.join(lines[-12:]))
time.sleep(0.5)
st = c.status()
print('after: init=%s state=%s fault=%s x=%s y=%s m1_flags=%s m2_flags=%s m1_rpm=%s m2_rpm=%s' % (
    st.get('init'), st.get('state'), st.get('fault'), st.get('x10'), st.get('y10'),
    st.get('m1_flags'), st.get('m2_flags'), st.get('m1_rpm'), st.get('m2_rpm')))
c.close()
