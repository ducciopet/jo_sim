"""Track age, scans above 100 ms and identical scans between reps, 108 runs of chain_timing27_aw.sh (SP = coda_v17sp, TA = coda_v18ta).
usage (ROS container, from the repository root): timing27_latency.py"""
import json, itertools, numpy as np
from multiprocessing import Pool
import timing26_score as t26
from timing26_score import one, F, T
t26.S.update(SP='timing27_aw', TA='timing27_aw')   # before the Pool: the workers inherit it
DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); NEW = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
if __name__ == '__main__':
    K = [(a, w, k) for w in DEV + NEW for a in ('SP', 'TA') for k in (1, 2, 3)]
    with Pool(8) as P: A = {x[0]: x[1:] for x in P.map(one, K, chunksize=1)}
    M = {'SP': [], 'TA': []}; L = {'SP': [], 'TA': []}; I = {'SP': [], 'TA': []}
    for w in DEV + NEW:
        for a in M:
            o = {t: np.mean([100 * np.mean([A[a, w, i][0][t][s] == A[a, w, j][0][t][s] for s in set(A[a, w, i][0][t]) & set(A[a, w, j][0][t])]) for i, j in itertools.combinations((1, 2, 3), 2)]) for t in (F, T)}
            q = [A[a, w, k][1][T] for k in (1, 2, 3)]; M[a] += [np.mean(x) for x in q]; L[a] += [y > 100 for x in q for y in x]; I[a].append(o[F])
            print(f'{w:6}{a} track age ms {np.mean([np.mean(x) for x in q]):5.1f} max {max(map(max, q)):4.0f} >100 ms {100 * np.mean([y > 100 for x in q for y in x]):4.1f}% | identical scans: boxes {o[F]:5.1f}% tracks {o[T]:5.1f}%')
    for a in M: print(f'{a}: mean track age {np.mean(M[a]):.1f} ms, scans above 100 ms {sum(L[a])} of {len(L[a])}, identical boxes {np.mean(I[a]):.1f}%')
    print('LATENCY RULE (TA not above SP):', 'PASSED' if np.mean(M['TA']) <= np.mean(M['SP']) else 'NOT PASSED')
    for key, (_, _, x) in A.items():
        if x['load_gate'] != 'quiet' or x['rerun_needed'] or x['flags']: print('flagged:', key, x['load_gate'], x['rerun_needed'], x['flags'], x['dropped_pct'])
