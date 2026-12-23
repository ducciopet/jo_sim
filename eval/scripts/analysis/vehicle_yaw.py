#!/usr/bin/env python3
"""Orientation of the vehicle boxes (23/12, offline): PCA (today) against an L-shape fit (Zhang et al. 2017, closeness criterion; geometry only), refitted on
the raw LiDAR points inside each published vehicle-class box, then the box completion (vehicle_box.py mode RI). Arms: RI = as published; PCA = control, refitted with
PCA on the same points; L = L-shape fit; V = L only when the robot is not in front of one side; E = + length along the flank (reach) from 2.5 m, W = from the class's largest width (final); T = points thinned to 10 cm. The cluster also holds camera points that are not here, hence the control.
usage (evaluation container): vehicle_yaw.py <dir with the track tables and pts/<window>.npz> <out csv>"""
import sys; S0, OUT = sys.argv[1:3]; sys.argv = [sys.argv[0], S0, OUT]
from vehicle_box_eval import *
ARMS = ('RI', 'PCA', 'L+UK', 'V+UK', 'VE+UK', 'VT+UK', 'VET+UK', 'VWT+UK')   # after +: the rules U / K of vehicle_box.py
def pca(p):
    d = p - p.mean(0); c = d.T @ d; return .5 * np.arctan2(2 * c[0, 1], c[0, 0] - c[1, 1])
TH = np.radians(np.arange(0, 90, 1.)); CS, SN = np.cos(TH), np.sin(TH)
def lfit(p, d0=.05, cap=400):
    if len(p) > cap: p = p[np.linspace(0, len(p) - 1, cap).astype(int)]
    u = p[:, :1] * CS + p[:, 1:] * SN; v = -p[:, :1] * SN + p[:, 1:] * CS
    du = np.minimum(u.max(0) - u, u - u.min(0)); dv = np.minimum(v.max(0) - v, v - v.min(0)); return TH[np.argmax((1 / np.maximum(np.minimum(du, dv), d0)).sum(0))]
def reach(P, r, X, cap, minl=VB.FACE, gap=1.):
    """rule E: a box with a side longer than a vehicle's width grows along the visible flank to the last point in line with it (0.2 m; steps <= gap; within the class cap)."""
    b = VB.norm(X); l, w, a = b[2:]; u, v = VB.loc(P[:, 0], P[:, 1], b[0], b[1], a); ru, rv = VB.loc(r[0], r[1], b[0], b[1], a)
    if l < minl: return X
    d = np.sort((-np.sign(ru) * u)[abs(v - np.sign(rv) * w / 2) <= .2]); d = d[d > l / 2]; e = l / 2
    for x in d:
        if x - e > gap: break
        e = x
    if e - l / 2 < .1 or e + l / 2 > cap: return X
    m = -np.sign(ru) * (e - l / 2) / 2; return b[0] + m * np.cos(a), b[1] + m * np.sin(a), e + l / 2, w, a
def thin(P, s=.1):
    """first point of each 10 cm cell, order kept: what the detector can send whole to the tracker (clouds above ~400 KB get lost)."""
    return P[np.sort(np.unique(np.floor(P.astype(np.float32).astype(float) / s).astype(np.int64), axis=0, return_index=True)[1])]
def refit2(p, npz, od, ext, minp=20, wide=True):
    """arm V: the L-shape fit unless the robot stands in front of one side only (it sees one face: the published box stays); ext: + rule E."""
    p = p.reset_index(drop=True); X = p[['x', 'y', 'l', 'w', 'yaw']].to_numpy(float).copy(); n = 0; K = p.index[p['class'].isin(VB.VEH)]
    for t, I in p.loc[K].groupby('t_ns').indices.items():
        if str(t) not in npz: continue
        Q = npz[str(t)].astype(float); r = np.array([np.interp(t / 1e9, od[:, 0], od[:, c]) for c in (1, 2)])
        for i in K[I]:
            b = X[i].copy(); u, v = VB.loc(Q[:, 0], Q[:, 1], b[0], b[1], b[4]); zk = abs(Q[:, 2] - p.z[i]) <= p.h[i] / 2 + .1; k = (abs(u) <= b[2] / 2 + .1) & (abs(v) <= b[3] / 2 + .1) & zk
            if k.sum() < minp: continue
            q = Q[k, :2] - b[:2]; a = lfit(q); c, s = np.cos(a), np.sin(a); u, v = q[:, 0] * c + q[:, 1] * s, -q[:, 0] * s + q[:, 1] * c; ru, rv = VB.loc(r[0], r[1], b[0], b[1], a)
            if u.min() <= ru <= u.max() or v.min() <= rv <= v.max(): continue
            U, V = (u.min() + u.max()) / 2, (v.min() + v.max()) / 2; X[i] = b[0] + U * c - V * s, b[1] + U * s + V * c, max(np.ptp(u), .02), max(np.ptp(v), .02), a; n += 1
            if ext: X[i] = reach(Q[zk], r, X[i], VB.CAP[p['class'][i]][0], VB.CAP[p['class'][i]][1] if wide else VB.FACE)
    q = p.copy(); q[['x', 'y', 'l', 'w', 'yaw']] = X; return q, n, []
def refit(p, npz, how, minp=20):
    p = p.reset_index(drop=True); X = p[['x', 'y', 'l', 'w', 'yaw']].to_numpy(float).copy(); n = 0; err = []
    for t, I in p[p['class'].isin(VB.VEH)].groupby('t_ns').indices.items():
        if str(t) not in npz: continue
        Q = npz[str(t)].astype(float); J = p.index[p['class'].isin(VB.VEH)][I]
        for i in J:
            b = X[i]; u, v = VB.loc(Q[:, 0], Q[:, 1], b[0], b[1], b[4]); k = (abs(u) <= b[2] / 2 + .1) & (abs(v) <= b[3] / 2 + .1) & (abs(Q[:, 2] - p.z[i]) <= p.h[i] / 2 + .1)
            if k.sum() < minp: continue
            q = Q[k, :2] - b[:2]; a = pca(q) if how == 'PCA' else lfit(q); err.append(VB.dyaw(pca(q), VB.norm(b)[4])); u, v = q[:, 0] * np.cos(a) + q[:, 1] * np.sin(a), -q[:, 0] * np.sin(a) + q[:, 1] * np.cos(a)
            U, V = (u.min() + u.max()) / 2, (v.min() + v.max()) / 2; X[i] = b[0] + U * np.cos(a) - V * np.sin(a), b[1] + U * np.sin(a) + V * np.cos(a), max(np.ptp(u), .02), max(np.ptp(v), .02), a; n += 1
    q = p.copy(); q[['x', 'y', 'l', 'w', 'yaw']] = X; return q, n, err
def yaw_err(p, gtcsv):   # [deg] error of the box nearest to each annotated vehicle > 3 m, boxes >= 2.5 m long
    g = pd.read_csv(gtcsv, keep_default_na=False); g = g[(g['class'] != '') & ~g['class'].isin(SMALL)].astype({q: float for q in 'x y l w yaw'.split()}); g = g[g.l > 3]; o = p[p.l.notna()]; by = dict(tuple(o.groupby('t_ns'))); T = np.array(sorted(by)); R = []
    for t, G in g.groupby('t_ns'):
        s = T[np.argmin(abs(T - t))]
        if abs(int(s) - int(t)) > 6e7: continue
        P = by[s][['x', 'y', 'l', 'w', 'yaw']].to_numpy(float)
        for z in G.itertuples():
            L = [VB.norm(b) for b in P if VB.on((z.x, z.y, z.l, z.w, z.yaw), b[0], b[1], .5)]
            if L: b = min(L, key=lambda b: np.hypot(b[0] - z.x, b[1] - z.y)); b[2] >= 2.5 and R.append(np.degrees(VB.dyaw(b[4], z.yaw)))
    return R
def one(j):
    s, d, w, k = j; js = json.load(open(f"eval/results/dev/{d}/e4/PS2/e3/PS2{'' if k == 1 else 'r' + str(k)}_{w}.json")); c = argparse.Namespace(**js['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); p0 = pd.read_pickle(f'{S}/{d}_{w}_{k}.pkl'); f = f'{S}/pts/{w}.npz'; npz = dict(np.load(f)) if os.path.exists(f) else {}; tz = {t: thin(P) for t, P in npz.items()}; R = []; E = []
    for m in ARMS:
        h, _, r = m.partition('+'); p, n, e = (p0, 0, []) if h == 'RI' or not npz else refit2(p0, tz if 'T' in h else npz, od, 'E' in h or 'W' in h, wide='W' in h) if h[0] == 'V' else refit(p0, npz, h); p = VB.complete(p, od, 'RI', r)[0]
        if m == 'PCA': E = e
        ye = yaw_err(p, c.gt) if npz else []
        q, gate, _ = C.joint_ignore(make_tracks(p.assign(**{'class': ''}).to_dict('records')), ign, fr, od, z, c); M = evaluate(gt, q, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate)).to_dict()
        R.append(dict(set=s, w=w, k=k, mode=m, fp=M['fp'], fn=M['fn'], idsw=M['idsw'], num_gt=M['num_gt'], refit=n, yaw=ye))
    return R, E
if __name__ == '__main__':
    with Pool(12) as P: Z = P.map(one, JOBS, chunksize=1)
    A = pd.DataFrame(sum((a for a, _ in Z), [])); A['err'] = A.fp + A.fn + A.idsw; A.drop(columns='yaw').to_csv(OUT, index=False); e = np.degrees(np.concatenate([b for _, b in Z])); print('control: PCA on these points vs published yaw [deg] median', np.median(e).round(1), 'p90', np.percentile(e, 90).round(1))
    for s, D in A.groupby('set'):
        b = D[D['mode'] == 'RI'].set_index(['w', 'k']).err; nk = D.k.nunique(); print('\n==', s)
        for m in ARMS:
            q = D[D['mode'] == m].set_index(['w', 'k']); x = q.err - b; pk = 100 * (1 - q.groupby('k').err.sum() / q.groupby('k').num_gt.sum()); y = np.concatenate(q.yaw.tolist()); print(f"{m:5s} MOTA {pk.mean():.2f} FP {q.fp.sum()/nk:.0f} FN {q.fn.sum()/nk:.0f} IDSW {q.idsw.sum()/nk:.0f} better/worse/tie {(x<0).sum()}/{(x>0).sum()}/{(x==0).sum()} | long boxes yaw error median {np.median(y):.1f} p75 {np.percentile(y,75):.1f} p90 {np.percentile(y,90):.1f} share >10 deg {(y>10).mean():.2f}")
        if s == 'dev': t = D.pivot_table(index='w', columns='mode', values='err'); print(t[t.max(axis=1) != t.min(axis=1)].round(0).to_string())
