"""Detection baseline + run-to-run noise floor from det_quality JSONs (arms differ only in the tracker,
so all arms/reps are replicas of the same detector). usage: detq_noise.py <dir>"""
import json, glob, sys, os, statistics as st
from collections import defaultdict
D = sys.argv[1]; M = ['covered', 'one_good', 'fragmented', 'swallowed']
runs = defaultdict(dict)  # (window) -> {arm_rep: json}
for f in sorted(glob.glob(f'{D}/*_r?.json')):
    b = os.path.basename(f)[:-5]; arm, rest = b.split('_', 1); win, rep = rest.rsplit('_', 1)
    runs[win][arm + rep] = json.load(open(f))
def pooled(sel, key):
    c = defaultdict(int)
    for j in sel:
        if key in j:
            for k, v in j[key]['_counts'].items(): c[k] += v
    n = c['n'] or 1
    return {m: 100.0 * c[m] / n for m in M} | {'n': c['n']}
out = {}
for key in ['person|all', 'person|in', 'person|out', 'bike|all', 'bike|in', 'bike|out', 'vehicle|all', 'vehicle|in', 'vehicle|out']:
    # one pooled set per replica (arm+rep), all windows
    reps = sorted({k for w in runs.values() for k in w})
    per = [pooled([runs[w][r] for w in runs if r in runs[w]], key) for r in reps]
    row = {}
    for m in M:
        v = [p[m] for p in per]; row[m] = (round(st.mean(v), 2), round(st.pstdev(v), 2), round(min(v), 2), round(max(v), 2))
    out[key] = {'n_per_replica': per[0]['n'], **row}
    print(f"{key:12s} n {per[0]['n']:5d} | " + ' | '.join(f"{m} {row[m][0]:5.1f} sd {row[m][1]:.2f} [{row[m][2]:.1f}-{row[m][3]:.1f}]" for m in M))
json.dump(out, open(f'{D}/noise_floor.json', 'w'), indent=1)
