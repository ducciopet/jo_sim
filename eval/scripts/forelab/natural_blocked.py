#!/usr/bin/env python3
"""Class-less confirmed tracks that advance naturally (tracker log, natural = 1) but are not published dynamic: which check holds them (order of block_reason.py) and what is there: a moving agent, a still one (centre within 1 m), nobody, or between.
'runs' = stretches of the same track under the same check. 'not annotated' = no annotation at that instant.
usage (evaluation container): natural_blocked.py coda <replays dir> <arm>   |   natural_blocked.py forelab <replays dir> <arm>"""
import os, sys, json, argparse; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); KIND, IN, ARM = sys.argv[1:4]; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd
B = '/home/duccio/datasets_SINS/derived/inputs30_root/derived/coda_windows'; SETS = {'dev': '0_t1 0_t2 0_t3 10_t1 10_t2 10_t3 10_t4 10_t5 16_t1'.split(), '2/3/18': '2_t1 2_t2 2_t3 2_t4 3_t1 3_t2 18_t1 18_t2 18_t3'.split()}
if KIND == 'forelab':
    import runpy; sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); SETS = {'forelab': sorted(p.name for p in Path(IN).iterdir() if p.is_dir())}
def gtof(w):
    if KIND == 'forelab': return {t: (M['allp'][t], g[['x', 'y']].to_numpy(float), g.state.astype(str).to_numpy()) for t, g in M['gt'].groupby('t_ns')}
    import coda_eval as C; from harness.ros_io import load_odometry
    c = argparse.Namespace(**json.load(open('eval/results/dev/inputs36_aw/IB_3_2.json'))['config']); c.gt = f'{B}/coda{w}_gt.csv'; c.odom = f'{B}/coda{w}_odom'; c.pd_everywhere = True; g = C.build_gt(c.gt, load_odometry(c.odom), c)[0]; g = g[g.x.notna()]
    raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw.x != '']; a = {t: q[['x', 'y']].to_numpy(float) for t, q in raw.groupby('t_ns')}; h = dict(tuple(g.groupby('t_ns'))); z = np.zeros((0, 2))
    return {t: (a[t], h[t][['x', 'y']].to_numpy(float) if t in h else z, h[t].state.astype(str).to_numpy() if t in h else np.array([])) for t in a}
def why(r): return 'slow' if not r.speed_ok else 'birth spot' if not r.left_ok else 'consistency' if not r.cons_ok else 'point veto' if 0 <= r.pm_frac < .5 else 'unsteady' if not r.motion_ev else 'disocclusion' if r.disocc else 'size gate' if not r.size_ok and r.dyn_ticks >= r.confirm_ticks else 'waiting'
def one(w):
    G = gtof(w); f = np.array(sorted(G)); L = pd.read_csv(f'{IN}/{w}/{ARM}.csv', on_bad_lines='skip', low_memory=False); L = L[(L.confirmed == 1) & (L.matched == 1) & (L.natural == 1) & L.cls.fillna('-').astype(str).isin(['-', ''])]; R = []
    for r in L.itertuples():
        k = np.abs(f / 1e9 - r.t).argmin(); now = 'not annotated'
        if abs(f[k] / 1e9 - r.t) < .03:
            a, m, s = G[f[k]]; d = np.hypot(*(a - (r.x, r.y)).T).min() if len(a) else 99; e = np.hypot(*(m - (r.x, r.y)).T) if len(m) else np.array([99.]); now = ('moving agent' if s[e.argmin()] == 'dynamic' else 'still agent') if e.min() < 1 else 'nobody' if d > 1 else 'other annotated'
        R.append((w, r.id, r.t, 'dynamic' if r.status == 'dynamic' else why(r), now, r.speed))
    return pd.DataFrame(R, columns='w id t why now v'.split())
if __name__ == '__main__':
    W = sum(SETS.values(), [])
    with Pool(6) as P: D = pd.concat(P.map(one, W, chunksize=1))
    D.to_csv(f'{IN}/natural_blocked_{ARM}.csv', index=False); pd.set_option('display.width', 200)
    for s, v in SETS.items():
        q = D[D.w.isin(v)]; print(f'== {s}: rows, then different tracks'); print(q.groupby(['why', 'now']).size().unstack(fill_value=0).to_string()); print(q.drop_duplicates(['w', 'id', 'why', 'now']).groupby(['why', 'now']).size().unstack(fill_value=0).to_string())
        b = q[(q.why == 'disocclusion')]; print('disocclusion by window (moving agent / nobody)', {w: (int((x.now == 'moving agent').sum()), int((x.now == 'nobody').sum())) for w, x in b.groupby('w')})
