"""24 runs of 25/12, BH (coda_v14bh) vs RP (coda_v16rp = + sampling_by_position + depth_cloud_reliable): are repeated runs closer, and does the latency stay the same.
Rules in the header of eval/scripts/final/chain_repeat16_aw.sh. env SET=repeat17_aw ARM=SP for the second set. usage (ROS container with jo_msgs): repeat16_score.py [e4 results dir]"""
import os, re, sys, json, itertools, numpy as np, rosbag2_py as r
from pathlib import Path
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as d
from vision_msgs.msg import Detection3DArray
N = Path.home() / 'datasets_SINS/derived/sins_final/dev' / os.environ.get('SET', 'repeat16_aw') / 'coda'; F = '/sins/dbscan_detector/fused/detections3d'
W = os.environ.get('WINDOWS', '18_w1 2_w3 16_w1 3_w1').split(); ARMS = ('BH', os.environ.get('ARM', 'RP')); PAIRS = ((1, 2), (1, 3), (2, 3))
def one(key):
    a, w, k = key; D = N / a / f'{w}_r{k}'; D = D.with_name(D.name + '_rerun') if (D / 'selected.json').exists() and '"use": "rerun"' in (D / 'selected.json').read_text() else D; M = json.load(open(D / 'manifest.json')); t = next(D.glob('*_logs/det.log')).read_text(errors='replace')
    f = lambda s: [float(x) for x in re.findall(r'\[INFO\] \[([\d.]+)\] \[preprocessing_node\]: ' + s, t)]
    li, q = f('lidar timing'), f(r'\[stereo_camera\] camera timing')
    lag = [(q[i] - li[i]) * 10 for i in range(min(len(q), len(li)))]   # clouds missing so far, one value every 50 clouds
    b = next(p for p in D.iterdir() if p.is_dir() and not p.name.endswith('_logs'))
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=str(b), storage_id=''), r.ConverterOptions('', '')); R.set_filter(r.StorageFilter(topics=[F])); X = {}
    while R.has_next():
        _, x, _ = R.read_next(); m = d(x, Detection3DArray)
        X[m.header.stamp.sec * 10**9 + m.header.stamp.nanosec] = sorted((round(p.bbox.center.position.x, 2), round(p.bbox.center.position.y, 2), round(p.bbox.size.x, 2)) for p in m.detections)
    return key, M, lag, X
if __name__ == '__main__':
    K = [(a, w, k) for a in ARMS for w in W for k in (1, 2, 3)]
    with Pool(12) as P: A = {x[0]: x[1:] for x in P.map(one, K, chunksize=1)}
    share = {}; win = 0
    print('identical fused boxes, % of the scans (pairs r1r2 r1r3 r2r3) and % of single boxes in common | stereo clouds missing at the 50th, r1 r2 r3')
    for w in W:
        for a in ARMS:
            s, c = [], []
            for i, j in PAIRS:
                x, y = A[a, w, i][2], A[a, w, j][2]; T = sorted(set(x) & set(y)); s.append(100 * np.mean([x[t] == y[t] for t in T]))
                c.append(100 * 2 * sum(len(set(x[t]) & set(y[t])) for t in T) / max(1, sum(len(set(x[t])) + len(set(y[t])) for t in T)))
            share[a, w] = np.mean(s)
            print(f'{w:6}{a}', ' '.join('%5.1f' % v for v in s), ' mean %5.1f' % np.mean(s), '| boxes', ' '.join('%5.1f' % v for v in c), '| missing', ' '.join('%.1f' % A[a, w, k][1][0] if A[a, w, k][1] else '-' for k in (1, 2, 3)))
        win += share[ARMS[1], w] > share['BH', w]
    print(f'RULE repeatability: {ARMS[1]} higher in {win} of {len(W)} windows (repeat16/17 asked 3 of 4)')
    L = {a: {q: [A[a, w, k][0]['latency_ms'][q] for w in W for k in (1, 2, 3)] for q in ('median', 'p90')} for a in ARMS}
    for a in ARMS: print(a, 'latency ms: median', L[a]['median'], '-> %.1f' % np.median(L[a]['median']), '| p90', L[a]['p90'], '-> %.1f' % np.median(L[a]['p90']), 'max %.1f' % max(L[a]['p90']))
    e = [np.median(L[ARMS[1]][q]) - np.median(L['BH'][q]) for q in ('median', 'p90')]; print(ARMS[1] + ' - BH, RULE of repeat16: median %+.1f p90 %+.1f ms (limit +2)' % tuple(e), 'PASSED' if max(e) <= 2 else 'NOT PASSED')
    for key, (M, *_) in A.items():
        if M['load_gate'] != 'quiet' or M['rerun_needed'] or M['flags']: print('FLAG', key, M['load_gate'], M['rerun_needed'], M['flags'])
    print('commits', {(a, A[a, w, k][0]['sins_commit'], A[a, w, k][0]['profile_md5']) for a, w, k in K}, 'max dropped %', max(max(m[0]['dropped_pct'].values()) for m in A.values()))
    if len(sys.argv) > 1:
        print('e4 errors FP+FN+IDSW, r1 r2 r3 (spread = max - min); reported only')
        for w in W:
            for a in ARMS:
                m = [json.load(open(f'{sys.argv[1]}/{a}/e3/{a if k == 1 else f"{a}r{k}"}_{w}.json'))['metrics']['full'] for k in (1, 2, 3)]; v = [q['fp'] + q['fn'] + q['idsw'] for q in m]
                print(f'{w:6}{a}', v, 'sum', sum(v), 'spread', max(v) - min(v), '| fp', [q['fp'] for q in m], 'fn', [q['fn'] for q in m], 'idsw', [q['idsw'] for q in m])
