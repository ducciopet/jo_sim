"""coda_v19pb (PB) against coda_v17sp (SP), 2+2 complete runs of 16_w1 interleaved. Rule in the header of chain_pbage30_aw.sh. usage (ROS container, from the repository root): pbage30_score.py"""
import json, re, glob, collections, numpy as np
import timing26_score as t26
from timing26_score import one, T, N
t26.S.update(SP='pbage30_aw', PB='pbage30_aw'); m = {}; miss = 0
for a in ('SP', 'PB'):
    m[a] = []
    for k in (1, 2):
        _, x1, x2 = one((a, '16_w1', k))[-3:]; q = x1[T]; m[a].append(np.mean(q)); v = json.load(open(f'eval/results/dev/pbage30_aw/e4/{a}/e3/{a if k == 1 else f"{a}r{k}"}_16_w1.json'))['metrics']['full']
        s = re.findall(r'points by box: found (\d+), missing (\d+)', open(glob.glob(str(N / f'pbage30_aw/coda/{a}/16_w1_r{k}/*_logs/det.log'))[0]).read()); miss += int(s[-1][1]) if s else 0
        print(a, f'r{k} track age ms mean {m[a][-1]:.2f} max {max(q):.0f}', dict(sorted(collections.Counter(np.round(q).astype(int).tolist()).items())), '| e4 errors %d (%d+%d+%d)' % (v['fp'] + v['fn'] + v['idsw'], v['fp'], v['fn'], v['idsw']), '| points', s[-1] if s else '-', '|', x2['load_gate'], 'rerun', x2['rerun_needed'], x2['sins_commit'])
d = np.mean(m['PB']) - np.mean(m['SP']); print(f"mean SP {np.mean(m['SP']):.2f} PB {np.mean(m['PB']):.2f} difference {d:+.2f} ms (rule: at most +1); scans without points {miss}:", 'PASSED' if d <= 1 and not miss else 'NOT PASSED')
