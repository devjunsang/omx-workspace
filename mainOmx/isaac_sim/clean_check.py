"""Clean check for mimic_replay outputs: a run passes when success=true and t1_top did not drop
more than 10 mm below its start height before the top grasp (frame int(top_grasp*30)).
Usage: python3 -I clean_check.py OUT_CSV RUN_FOLDER... (each folder holds report.json + run*.npz)"""
import csv, json, sys, os, glob
import numpy as np
out = sys.argv[1]; rows = []
for f in sys.argv[2:]:
    rep = json.load(open(os.path.join(f, 'report.json'))); tg = int(rep['segments_s']['top_grasp'] * 30)
    for i, r in enumerate(rep['runs']):
        p = os.path.join(f, 'run%03d.npz' % i)
        if not os.path.exists(p): continue
        d = np.load(p); top = d['t1_top'][:tg, :3]
        dz = (top[0, 2] - top[:, 2].min()) * 1000; xy = np.linalg.norm(top[:, :2] - top[0, :2], axis=1).max() * 1000
        rows.append(dict(folder=os.path.basename(f.rstrip('/')), episode=rep['episode'], run=i, success=bool(r['success']),
                         top_dz_min_mm=round(dz, 1), top_xy_max_mm=round(xy, 1), clean=bool(dz <= 10), passed=bool(r['success'] and dz <= 10)))
with open(out, 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
from collections import defaultdict
s = defaultdict(lambda: [0, 0, 0])
for r in rows: k = r['folder']; s[k][0] += 1; s[k][1] += r['success']; s[k][2] += r['passed']
for k, v in s.items(): print(f'{k}: runs {v[0]} success {v[1]} passed {v[2]}')
print('TOTAL', [sum(v[i] for v in s.values()) for i in range(3)])
