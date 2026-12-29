#!/usr/bin/env python3
"""Second look at class_life.py's rows: the missed agents without a track, those YOLO does not see, and the false boxes that hold a class (29/12).
usage (evaluation container): class_life_more.py <runs dir of an arm> <arm> <e4 json dir> <rows csv.gz>"""
import sys; D, ARM, E, F = sys.argv[1:5]; sys.argv[4] = '/dev/null'
import class_life as K
from class_life import *
from class_life import _match
def false(w):             # unmatched published boxes of e4: class held, how long since the object had it, what is there
    c = argparse.Namespace(**json.load(open(f'{E}/e4_{ARM}_{w.replace("_s", "_w")}.json'))['config']); run = f'{D}/{w}_r1/{ARM}_v2_coda{w}'; od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(run)[0]; p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c)
    cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate); grid = make_grid(gt, cfg); raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != '']; by = {int(t): (g[['x', 'y', 'l', 'w', 'yaw']].astype(float).to_numpy(), [GRP.get(q, 'other') for q in g['class']]) for t, g in raw.groupby('t_ns')}
    TR, DE = grab(run, '/sins/tracker/tracks'), grab(run, '/sins/dbscan_detector/fused/detections3d'); at, ad = np.array(sorted(TR)), np.array(sorted(DE)); pick = lambda ts, t: int(ts[max(np.searchsorted(ts / 1e9, t + 1e-6, side='right') - 1, 0)]); R = []; last = {}
    for t, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        P = gate(t, G, P); T, X = TR[pick(at, t)], DE[pick(ad, t)]; f = by.get(pick(fr, t), (np.zeros((0, 5)), []))
        for i, b, q in zip(range(9999), T[0], T[2]):
            if any(X[2][j] for j in np.flatnonzero(on(X[0], b[0], b[1], .3))): last[T[3][i]] = t
        ok = {j for _, j, _ in _match(G, P, c.match_dist)[0]}
        for j, u in enumerate(P):
            if j in ok: continue
            x, y = u[1:3]; h = [i for i in np.flatnonzero(on(T[0], x, y, .3)) if T[1][i] != 'static']; h = min(h, key=lambda i: np.hypot(*(T[0][i, :2] - (x, y)))) if h else None; a = np.flatnonzero(on(f[0], x, y)) if len(f[0]) else []; near = bool(len(f[0])) and np.hypot(f[0][:, 0] - x, f[0][:, 1] - y).min() <= 2
            cl = GRP.get(T[2][h], '') if h is not None else ''; ago = t - last.get(T[3][h], -1e9) if h is not None else np.nan
            R.append(dict(w=w, t=round(t - grid[0], 1), state=u[3], cls=cl, tid=T[3][h] if h is not None else '', fresh='-' if not cl else 'now' if ago < .05 else '<1.6 s' if ago <= 1.6 else 'memory', there='same kind' if cl and any(f[1][i] == cl for i in a) else 'agent of another kind' if cl and len(a) else 'on an agent' if len(a) else 'within 2 m' if near else 'nothing'))
    return R
if __name__ == '__main__':
    pd.set_option('display.width', 230); pd.set_option('display.max_rows', 300); A = pd.read_csv(F, keep_default_na=False); A['missed'] = A.missed.astype(str) == 'True'; N = len(A)
    B = A[A.link.str.startswith('b')].copy(); B['object'] = np.where(B.ndet > 0, np.where(B.dcls != '', 'object with class', 'object, no class'), 'no object'); B['yolo'] = np.where(B.imgs == 0, 'outside images', np.where(B.ycls != '', 'YOLO sees it', 'YOLO does not')); B['pts'] = pd.cut(B.npts, [0, 4, 9, 29, 99, 1e6], labels=['1-4', '5-9', '10-29', '30-99', '100+'], include_lowest=True)
    print('1. NO TRACK: object x YOLO'); print(B.groupby(['state', 'object', 'yolo']).size().unstack(fill_value=0).assign(points=lambda q: (100 * q.sum(axis=1) / N).round(2)).to_string()); print(B.groupby(['state', 'object', 'pts'], observed=False).size().unstack().to_string()); print(B.groupby(['state', 'before']).size().to_string())
    g = B.groupby(['w', 'id', 'grp', 'state']).agg(rows=('t', 'size'), npts=('npts', 'median'), rng=('rng', 'median'), obj=('ndet', lambda s: (s > 0).mean()), seen=('ycls', lambda s: (s != '').mean())).sort_values('rows', ascending=False); print(f'agents {len(g)}, worst 15 hold {g.rows.head(15).sum()} of {g.rows.sum()}'); print(g.head(15).round(2).to_string())
    Y = A[A.link.str.startswith('e')]; print('\n2. YOLO DOES NOT SEE: best overlap of a 2D box with the projected agent'); print(Y.groupby(['w', 'grp', 'state', pd.cut(Y.iou.astype(float), [-1, 0, .1, .2, .3])], observed=False).size().unstack().query('`(-1.0, 0.0]` + `(0.0, 0.1]` + `(0.1, 0.2]` + `(0.2, 0.3]` > 9' if False else 'index == index').loc[lambda q: q.sum(axis=1) > 9].to_string()); print('seen at least once earlier in the window:', (Y.seen_before.astype(int) > 0).mean().round(2), '| in how many scans, quartiles', np.percentile(Y.seen_before.astype(int), [25, 50, 75]))
    with Pool(9) as P: Z = pd.DataFrame(sum(P.map(false, W, chunksize=1), []))
    print(f'\n3. FALSE BOXES {len(Z)}: class held, fresh or not, what is there'); print(Z.groupby(['state', 'cls', 'fresh', 'there']).size().unstack(fill_value=0).assign(all=lambda q: q.sum(axis=1)).to_string()); q = Z[Z.cls != ''].groupby(['w', 'tid', 'cls']).size().sort_values(ascending=False); print(f'false boxes with a class: {q.sum()} on {len(q)} tracks, worst 10 hold {q.head(10).sum()}'); print(q.head(10).to_string())
