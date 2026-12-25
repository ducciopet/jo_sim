"""Where the time goes, BH vs RP (24 runs of 25/12): stage times the nodes write in det.log (real ms, not the 25 ms steps of the simulated clock) + distribution of the track latency.
env SET=repeat17_aw ARM=SP for the second set. usage (host python, no ROS needed): repeat16_latency.py"""
import os, re, numpy as np
from pathlib import Path
ARMS = ('BH', os.environ.get('ARM', 'RP'))
N = Path.home() / 'datasets_SINS/derived/sins_final/dev' / os.environ.get('SET', 'repeat16_aw') / 'coda'
Q = {'scan age at start': r'scan age at processing start (-?[\d.]+) ms', 'detector lidar ms': r'dbscan \|.*?tall/low splits: [\d.]+\) ([\d.]+)ms', 'detections age at tracker': r'detections age at callback start (-?[\d.]+) ms',
     'tracker prep': r'\(median/max of 50, ms\): prep ([\d.]+)', 'tracker assoc': r' assoc ([\d.]+)', 'tracker matched': r' matched ([\d.]+)', 'tracker publish': r' publish ([\d.]+)', 'tracks': r'\| tracks (\d+)',
     'stereo age at start': r'frame age at start (-?[\d.]+) ms', 'stereo processing ms': r'frame age at start -?[\d.]+ ms, processing ([\d.]+) ms', 'lidar pts': r'lidar: pts=([\d.]+)', 'boxes': r'lidar: pts=[\d.]+ clusters=[\d.]+ boxes=([\d.]+)'}
for w in '18_w1 2_w3 16_w1 3_w1'.split():
    print('==', w, '(median per run, r1 r2 r3)')
    T = {(a, k): next((N / a / f'{w}_r{k}').glob('*_logs/det.log')).read_text(errors='replace') for a in ARMS for k in (1, 2, 3)}
    for n, p in Q.items():
        v = {a: [np.median([float(x) for x in re.findall(p, T[a, k])] or [np.nan]) for k in (1, 2, 3)] for a in ARMS}
        print(f'  {n:26}', 'BH', ' '.join('%7.1f' % x for x in v['BH']), '| ' + ARMS[1], ' '.join('%7.1f' % x for x in v[ARMS[1]]), '| diff %+.1f' % (np.mean(v[ARMS[1]]) - np.mean(v['BH'])))
