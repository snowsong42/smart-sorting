import csv
from pathlib import Path

ROOT = Path(r"D:\EE\project\stm32h750\release\docs\1218解决coreXY（临时）\trials")

# ---------- motion segments (moves + transits) with the handoff's required columns ----------
mot = list(csv.DictReader(open(ROOT / 'motion' / 'motion.csv', encoding='utf-8-sig')))
tr = list(csv.DictReader(open(ROOT / 'motion' / 'transit.csv', encoding='utf-8-sig')))

def go_cmd(tx, ty):
    return "go %.1f %.1f" % (int(tx) / 10.0, int(ty) / 10.0)

rows = []
for r in mot:
    rows.append({
        '时间': r['wall_time'], '类型': 'move', '组别': r['group'], '点位': r['point'],
        '方向': r['direction'], '轮次': r['round'], '段': r['seq'],
        '校验模式': 'fixed_0x6B', '指令': go_cmd(r['target_x10'], r['target_y10']),
        '目标XY(0.1mm)': r['target_x10'] + ',' + r['target_y10'],
        '反馈XY(0.1mm)': (r['final_x10'] + ',' + r['final_y10']) if r['final_x10'] != 'NA' else 'NA',
        'M1状态': r['m1_flags'], 'M1转速': r['m1_rpm'], 'M2状态': r['m2_flags'], 'M2转速': r['m2_rpm'],
        '故障': r['fault'], '到位': r['arrived'], '耗时ms': r['duration_ms'],
        '终点偏差(0.1mm)': (r['dev_x10'] + ',' + r['dev_y10']) if r['dev_x10'] != 'NA' else 'NA',
        '法向漂移(0.1mm)': r['normal_drift_x10'], '现场观察': 'NA', '备注': r['note'] or ('err=' + r['error'] if r['error'] else ''),
    })
for r in tr:
    rows.append({
        '时间': r['wall_time'], '类型': 'transit', '组别': r['group'],
        '点位': r['from_point'] + '->' + r['to_point'], '方向': 'transit', '轮次': 'NA',
        '段': r['seg'], '校验模式': 'fixed_0x6B', '指令': go_cmd(r['target_x10'], r['target_y10']),
        '目标XY(0.1mm)': r['target_x10'] + ',' + r['target_y10'],
        '反馈XY(0.1mm)': (r['final_x10'] + ',' + r['final_y10']) if r['final_x10'] != 'NA' else 'NA',
        'M1状态': r['m1_flags'], 'M1转速': r['m1_rpm'], 'M2状态': r['m2_flags'], 'M2转速': r['m2_rpm'],
        '故障': r['fault'], '到位': r['arrived'], '耗时ms': r['duration_ms'],
        '终点偏差(0.1mm)': 'NA', '法向漂移(0.1mm)': 'NA', '现场观察': 'NA', '备注': r['note'] or ('err=' + r['error'] if r['error'] else ''),
    })
rows.sort(key=lambda x: x['时间'])
if rows:
    with (ROOT / 'motion' / 'segments.csv').open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

# ---------- static samples with required columns ----------
st = list(csv.DictReader(open(ROOT / 'static' / 'static.csv', encoding='utf-8-sig')))
srows = []
for r in st:
    srows.append({
        '时间': r['wall_time'], '组别': 'static-r' + r['round'], '点位': r['point'], '方向': 'static',
        '轮次': r['round'], '段': r['seq'], '校验模式': 'fixed_0x6B', '指令': 'status',
        '目标XY(0.1mm)': 'NA', '反馈XY(0.1mm)': (r['x10'] + ',' + r['y10']) if r['x10'] != 'NA' else 'NA',
        'M1状态': r['m1_flags'], 'M1转速': r['m1_rpm'], 'M2状态': r['m2_flags'], 'M2转速': r['m2_rpm'],
        '故障': r['fault'], '完整应答': r['complete'], '耗时ms': r['latency_ms'],
        '现场观察': 'NA', '备注': r['note'],
    })
with (ROOT / 'static' / 'samples.csv').open('w', encoding='utf-8-sig', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(srows[0].keys()))
    w.writeheader()
    w.writerows(srows)
print('segments.csv rows:', len(rows), '| samples.csv rows:', len(srows))
