"""6 complete runs of 26/12 (RF = coda_v17sp at sins da24033) against the BH and SP runs of sampling17_aw, same windows, another day. Rules in the header of
eval/scripts/final/chain_repeat18_aw.sh. usage (ROS container): repeat18_score.py [results dir with e4/RF/e3]"""
import sys, json, itertools, numpy as np, rosbag2_py as r
from pathlib import Path
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as d
from vision_msgs.msg import Detection3DArray
from rosidl_runtime_py.utilities import get_message as g
N = Path.home() / 'datasets_SINS/derived/sins_final/dev'; F, T = '/sins/dbscan_detector/fused/detections3d', '/sins/tracker/tracks'; W = ('10_w1', '18_w2', '2_w3')
S = {'BH': 'sampling17_aw', 'SP': 'sampling17_aw', 'RF': 'repeat18_aw'}
def one(key):
    a, w, k = key; D = N / S[a] / 'coda' / a / f'{w}_r{k}'
    if (D / 'selected.json').exists() and json.load(open(D / 'selected.json'))['use'] == 'rerun': D = D.with_name(D.name + '_rerun')
    b = next(p for p in D.iterdir() if p.is_dir() and not p.name.endswith('_logs')); R = r.SequentialReader(); R.open(r.StorageOptions(uri=str(b), storage_id=''), r.ConverterOptions('', ''))
    Y = {t.name: t.type for t in R.get_all_topics_and_types()}; R.set_filter(r.StorageFilter(topics=[F, T])); X = {F: {}, T: {}}; age = {F: [], T: []}
    while R.has_next():
        t, x, c = R.read_next(); m = d(x, g(Y[t])); s = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec; age[t].append((c - s) / 1e6)
        X[t][s] = sorted((round(p.bbox.center.position.x, 2), round(p.bbox.center.position.y, 2), round(p.bbox.size.x, 2)) for p in m.detections)
    return key, X, age, json.load(open(D / 'manifest.json'))
if __name__ == '__main__':
    K = [(a, w, k) for w in W for a in S for k in ((1, 2) if a == 'RF' else (1, 2, 3))]
    with Pool(8) as P: A = {x[0]: x[1:] for x in P.map(one, K, chunksize=1)}
    ok = 0; M = {a: [] for a in S}
    for w in W:
        for a in S:
            ks = [k for b, v, k in K if (b, v) == (a, w)]; o = {}
            for t in (F, T): o[t] = np.mean([100 * np.mean([A[a, w, i][0][t][s] == A[a, w, j][0][t][s] for s in set(A[a, w, i][0][t]) & set(A[a, w, j][0][t])]) for i, j in itertools.combinations(ks, 2)])
            q = [A[a, w, k][1][T] for k in ks]; M[a].append(np.mean([np.mean(x) for x in q])); ok += a == 'RF' and o[F] >= 90
            e = ''
            if len(sys.argv) > 1:
                R = Path(sys.argv[1] if a == 'RF' else 'eval/results/dev/sampling17_aw') / 'e4' / a / 'e3'; v = [json.load(open(R / f'{a if k == 1 else f"{a}r{k}"}_{w}.json'))['metrics']['full'] for k in ks]
                e = ' | e4 errors ' + ' '.join(str(m['fp'] + m['fn'] + m['idsw']) for m in v)
            print(f'{w:6}{a} identical scans: boxes {o[F]:5.1f}% tracks {o[T]:5.1f}% | track age ms mean {M[a][-1]:.1f}, >100 ms {100 * np.mean([y > 100 for x in q for y in x]):.1f}%, max {max(map(max, q)):.0f}{e}')
    m = {a: np.mean(v) for a, v in M.items()}
    print(f'RULE 1 repeatability: {ok} of 3 windows at 90% or more ->', 'PASSED' if ok == 3 else 'NOT PASSED')
    print('RULE 2 track age, ms:', {a: round(float(v), 1) for a, v in m.items()}, 'PASSED' if m['RF'] <= min(m['BH'], m['SP']) + 2 else 'NOT PASSED')
    for key, (_, _, x) in A.items():
        if key[0] == 'RF': print(key, x['load_gate'], 'rerun needed', x['rerun_needed'], x['flags'], 'dropped %', x['dropped_pct'], x['sins_commit'])
