"""5 complete runs of coda_v19pb (PB) against coda_v17sp (SP, timing27_aw). Rules in the header of chain_points29_aw.sh. usage (ROS container, from the repository root): points29_score.py"""
import json, re, glob, itertools, numpy as np
from multiprocessing import Pool
import timing26_score as t26
from timing26_score import one, F, T, N
t26.S.update(SP='timing27_aw', PB='points29_aw'); KS = {('SP', w): (1, 2, 3) for w in ('10_w1', 'w1', '16_w1')} | {('PB', '10_w1'): (1, 2), ('PB', 'w1'): (1, 2), ('PB', '16_w1'): (1,)}
if __name__ == '__main__':
    K = [(a, w, k) for (a, w), ks in KS.items() for k in ks]
    with Pool(8) as P: A = {x[0]: x[1:] for x in P.map(one, K, chunksize=1)}
    miss = 0; ok = True
    for w in ('10_w1', 'w1', '16_w1'):
        m = {}
        for a in ('SP', 'PB'):
            ks = KS[a, w]; q = [A[a, w, k][1][T] for k in ks]; m[a] = np.mean([np.mean(x) for x in q]); e = []
            for k in ks: v = json.load(open(f'eval/results/dev/{t26.S[a]}/e4/{a}/e3/{a if k == 1 else f"{a}r{k}"}_{w}.json'))['metrics']['full']; e.append('%d (%d+%d+%d)' % (v['fp'] + v['fn'] + v['idsw'], v['fp'], v['fn'], v['idsw']))
            i = [np.mean([A[a, w, x][0][T][s] == A[a, w, y][0][T][s] for s in set(A[a, w, x][0][T]) & set(A[a, w, y][0][T])]) for x, y in itertools.combinations(ks, 2)]
            print(f'{w:6}{a} track age ms mean {m[a]:.1f} max {max(map(max, q)):.0f} >100 ms {100 * np.mean([y > 100 for x in q for y in x]):.1f}% | tracks identical between reps', f'{100 * np.mean(i):.1f}%' if i else '-', '| e4 errors (false+missed+switches)', ' '.join(e))
        ok &= m['PB'] <= m['SP'] + 1
    for w, k in ((w, k) for (a, w), ks in KS.items() if a == 'PB' for k in ks):
        s = re.findall(r'points by box: found (\d+), missing (\d+), wait max ([\d.]+) ms, largest (\d+) kB', open(glob.glob(str(N / f'points29_aw/coda/PB/{w}_r{k}/*_logs/det.log'))[0]).read())[-1]; miss += int(s[1]); x = A['PB', w, k][2]
        print(w, f'r{k} points found {s[0]} missing {s[1]} wait max {s[2]} ms largest {s[3]} kB |', x['load_gate'], 'rerun', x['rerun_needed'], 'dropped %', max(x['dropped_pct'].values()), x['sins_commit'])
    print('RULE 1 points in every scan:', 'PASSED' if not miss else 'NOT PASSED'); print('RULE 2 track age:', 'PASSED' if ok else 'NOT PASSED')
