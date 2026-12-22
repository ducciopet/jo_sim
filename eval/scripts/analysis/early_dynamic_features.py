#!/usr/bin/env python3
"""Can the early out-of-view motion candidates of early_dynamic_offline.py (S2E.5) be told apart from false motion? (22/12, CODa DEV, PS2, 5 reps)
Each candidate row: 1 = within 1 m of an annotated MOVING agent, 0 = no annotation within 2 m (others dropped). AUC per physical feature, and a
logistic model tested leave-one-window-out. -> eval/results/dev/early_dynamic_offline/features.txt"""
import itertools, sys, json, os
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path
import numpy as np, pandas as pd
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import early_dynamic_offline as E, coda_eval as C, argparse
from harness.ros_io import load_odometry, typestore, stamp_ns
from rosbags.highlevel import AnyReader
FE = 'speed h L W n_ok age straight ego_par ego_speed range near_dyn size_sd'.split()


def one(j):
    w, k = j; c = json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/{E.nm(w, k)}'))['config']; od = load_odometry(c['odom']); a = argparse.Namespace(**c); gt, _, fr, _ = C.build_gt(c['gt'], od, argparse.Namespace(**{**c, 'range': 1e9, 'pd_everywhere': True, 'min_pts': 0}))
    raw = pd.read_csv(c['gt'], keep_default_na=False); raw = raw[raw['class'] != '']; A = {t: g[['x', 'y']].to_numpy(float) for t, g in raw.groupby('t_ns')}; Dy = {t: g[['x', 'y']].to_numpy(float) for t, g in gt[gt.state == 'dynamic'].groupby('t_ns')}; ft = fr / 1e9
    uy = np.unwrap(od[:, 3]); H = defaultdict(list); run = defaultdict(int); out = []; lo, hi = BEAR; I = lambda t, i: np.interp(t, od[:, 0], od[:, i])
    with AnyReader([Path(c['run'])], default_typestore=typestore()) as r:
        for x, _, b in r.messages([x for x in r.connections if x.topic == '/sins/tracker/tracks']):
            m = r.deserialize(b, x.msgtype); t = stamp_ns(m.header) / 1e9; rx, ry = I(t, 1), I(t, 2); ra = np.interp(t, od[:, 0], uy); dyn = [(d.bbox.center.position.x, d.bbox.center.position.y) for d in m.detections if d.results[0].hypothesis.class_id == 'dynamic']
            for d in m.detections:
                p, s, v = d.bbox.center.position, d.bbox.size, d.results[0].pose.pose.position; L, B = max(s.x, s.y), min(s.x, s.y); sp = float(d.results[0].hypothesis.score); h = H[d.id]; h.append((t, p.x, p.y, sp, L, s.z)); z = [q for q in h[-15:] if q[0] >= t - 1]; el = t - z[0][0]; q = np.array([y[3] for y in h[-5:]])
                net1 = np.hypot(p.x - z[0][1], p.y - z[0][2]); good = sp >= .25 and abs(L - .5) < .8 and abs(B - .5) < .8 and abs(s.z - 1.7) < 1 and np.hypot(p.x - h[0][1], p.y - h[0][2]) >= max(.3, .5 * L) and net1 >= .5 * sp * el and q.std() <= .5 * q.mean(); run[d.id] = run[d.id] + 1 if good and el >= .5 else 0
                an = (np.arctan2(p.y - ry, p.x - rx) - ra + np.pi) % (2 * np.pi) - np.pi
                if d.results[0].hypothesis.class_id != 'static' or len(d.results) > 1 or run[d.id] < 2 or lo <= an <= hi: continue
                R = np.hypot(p.x - rx, p.y - ry); T = fr[np.argmin(abs(ft - t))]
                if R > 20 or R < 1.2 or abs(T / 1e9 - t) > .06: continue
                dd = min(np.hypot(*(Dy[T] - (p.x, p.y)).T), default=99) if T in Dy else 99; da = min(np.hypot(*(A[T] - (p.x, p.y)).T), default=99) if T in A else 99
                if dd > 1 and da < 2: continue
                xy = np.array([y[1:3] for y in z]); path = np.hypot(*np.diff(xy, axis=0).T).sum(); ex, ey = I(t + .2, 1) - I(t - .2, 1), I(t + .2, 2) - I(t - .2, 2); es = np.hypot(ex, ey) / .4
                out.append((w, k, d.id, int(dd <= 1), sp, s.z, L, B, run[d.id], len(h), net1 / max(path, 1e-6), (v.x * ex + v.y * ey) / .4 / max(sp, 1e-6), es, R, min([np.hypot(u[0] - p.x, u[1] - p.y) for u in dyn], default=30), np.std([y[4] for y in z])))
    return out


if __name__ == '__main__':
    BEAR = E.bearings()
    with Pool(14) as p: D = pd.DataFrame([r for x in p.imap_unordered(one, itertools.product(E.W, E.K)) for r in x], columns=['w', 'k', 'trk', 'y'] + FE)
    from sklearn.metrics import roc_auc_score as auc
    from sklearn.linear_model import LogisticRegression; from sklearn.pipeline import make_pipeline; from sklearn.preprocessing import StandardScaler
    f = open('eval/results/dev/early_dynamic_offline/features.txt', 'w'); P = lambda *a: (print(*a), print(*a, file=f))
    P('candidate rows per rep: real', D.y.sum() / 5, 'false', (1 - D.y).sum() / 5); P(pd.DataFrame({'AUC': {c: round(auc(D.y, D[c]), 2) for c in FE}, 'real': D[D.y == 1][FE].median().round(2), 'false': D[D.y == 0][FE].median().round(2)}).to_string())
    s = pd.Series(0., D.index)
    for w in D.w.unique():
        a, b = D[D.w != w], D[D.w == w]; s[b.index] = make_pipeline(StandardScaler(), LogisticRegression(max_iter=1000)).fit(a[FE], a.y).decision_function(b[FE])
    P('all features, leave-one-window-out AUC', round(auc(D.y, s), 3)); o = D.assign(s=s).sort_values('s', ascending=False)
    for q in (.05, .1, .2, .4): n = int(len(o) * q); P(f'  best {q:.0%} rows: real {o.y[:n].sum() / 5:.0f} false {(1 - o.y[:n]).sum() / 5:.0f} per rep')
