#!/usr/bin/env python3
"""Does the share of the looks separate a class rightly kept in memory from a false one (29/12)? For every published still box whose track holds a class, over the past life of that track:
  look   a scan with its box in an image (centre inside, >= 12 px wide, YOLO frame within 0.12 s); hit = a 2D box of the same kind with IoU >= 0.3 with the projected box
MEMORY row = last hit more than 1.6 s ago (or never). true = on an annotated agent of that kind, false = nothing annotated within 1 m; within 20 m of the robot. No score, nothing chosen here.
usage (evaluation container): class_looks.py <runs dir of an arm> <arm> <e4 json dir> <out csv.gz>"""
import sys; D, ARM, E, OUTF = sys.argv[1:5]; sys.argv = ['x', D, ARM, E, '/dev/null']
from class_life import *
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/e4_{ARM}_{w.replace("_s", "_w")}.json'))['config']); run = f'{D}/{w}_r1/{ARM}_v2_coda{w}'; od = load_odometry(c.odom); pr = load_obstacles(run)[0]; raw = pd.read_csv(c.gt, keep_default_na=False); fr = np.unique(raw.t_ns.astype(np.int64)); raw = raw[raw['class'] != '']
    by = {int(t): (g[['x', 'y', 'l', 'w', 'yaw']].astype(float).to_numpy(), [GRP.get(q, 'other') for q in g['class']]) for t, g in raw.groupby('t_ns')}; st, odm, yolo, _ = read_cam(run); ot = np.array([x[0] for x in odm]); ys = {k: np.array(sorted(yolo[k]), np.int64) for k in CAMS if yolo.get(k)}; Ti = {}
    Tc = {k: chain(st, f'{k}_color_optical_frame') for k in ys}; e = np.array([(i, j, k) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)] + [(0, 0, 0)], float) / 2; pub = {int(t): set(map(int, g.track_id)) for t, g in pr[pr.l.notna()].groupby('t_ns')}; L = {}; R = []
    for m in read(run, '/sins/tracker/tracks'):
        t = stamp_ns(m.header)
        for d in m.detections:
            i = int(d.id.split('_')[-1]); k = d.results[1].hypothesis.class_id if len(d.results) > 1 else ''; g = GRP.get(k, ''); b = d.bbox; p = b.center.position; s = L.setdefault(i, dict(n=0, h={}, last={}, born=t)); looked = False; y = yaw_from_quat(b.center.orientation); cy, sy = np.cos(y), np.sin(y); q = e * (b.size.x, b.size.y, b.size.z); X = np.c_[p.x + q[:, 0] * cy - q[:, 1] * sy, p.y + q[:, 0] * sy + q[:, 1] * cy, p.z + q[:, 2], np.ones(9)]; got = set()
            for cam, ts in ys.items():
                f = int(ts[np.argmin(np.abs(ts - t))])
                if abs(f - t) > 1.2e8 or Tc[cam] is None: continue
                if (cam, f) not in Ti: Ti[cam, f] = np.linalg.inv(odm[int(np.argmin(np.abs(ot - f / 1e9)))][1] @ Tc[cam])
                P = X @ Ti[cam, f].T; fx, fy, cx, cv, WW, HH = CAMS[cam]
                if (P[:, 2] < .3).any(): continue
                u, v = fx * P[:, 0] / P[:, 2] + cx, fy * P[:, 1] / P[:, 2] + cv
                if not (0 <= u[8] < WW and 0 <= v[8] < HH): continue
                z = (max(u.min(), 0), max(v.min(), 0), min(u.max(), WW), min(v.max(), HH))
                if z[2] - z[0] < 12: continue
                looked = True; got |= {GRP[o[4]] for o in yolo[cam][f] if o[4] in GRP and iou(z, (o[0] - o[2] / 2, o[1] - o[3] / 2, o[0] + o[2] / 2, o[1] + o[3] / 2)) >= .3}
            s['n'] += looked
            for o in got: s['h'][o] = s['h'].get(o, 0) + 1; s['last'][o] = t
            if not g or d.results[0].hypothesis.class_id != 'potentially_dynamic' or i not in pub.get(t, ()): continue
            f = fr[np.argmin(np.abs(fr - t))]
            if abs(f - t) > 1e8: continue
            a = by.get(int(f), (np.zeros((0, 5)), [])); near = np.flatnonzero(on(a[0], p.x, p.y, .5)) if len(a[0]) else []; far = not len(a[0]) or (np.hypot(a[0][:, 0] - p.x, a[0][:, 1] - p.y).min() > 1 and not len(near))
            R.append(dict(w=w, t_ns=t, tid=i, x=p.x, y=p.y, cls=g, looks=s['n'], hits=s['h'].get(g, 0), ago=(t - s['last'].get(g, -10**18)) / 1e9, image=looked, truth='true' if any(a[1][j] == g for j in near) else 'false' if far else 'other'))
    if not R: print(w, 'no still box with a class'); return pd.DataFrame()
    A = pd.DataFrame(R); return A[C.robot_dist(A, od) <= 20]
if __name__ == '__main__':
    pd.set_option('display.width', 200)
    with Pool(9) as P: A = pd.concat(P.map(one, W, chunksize=1), ignore_index=True)
    A['mem'] = A.ago > 1.6; A['share'] = A.hits / A.looks.clip(lower=1); A.to_csv(OUTF, index=False, float_format='%.3f'); A['key'] = A.w + '#' + A.tid.astype(str); print(A.groupby(['mem', 'image', 'truth']).agg(rows=('key', 'size'), tracks=('key', 'nunique')).unstack(fill_value=0).to_string())
    for k, M in (('box now outside the images', A[A.mem & ~A.image]), ('box now in an image', A[A.mem & A.image])):
        for c, b in (('hits', [-1, 0, 1, 2, 4, 9, 1e6]), ('looks', [-1, 0, 4, 9, 19, 49, 1e6]), ('share', [-1, 0, .05, .1, .2, .5, 2])): print(f'\nMEMORY, {k}, by {c}: rows | tracks'); print((lambda Q: Q.assign(b_=pd.cut(Q[c], b)))(M[M.truth != 'other']).pivot_table(index='b_', columns=['truth'], values='key', aggfunc=['size', 'nunique'], observed=False).fillna(0).astype(int).to_string())
    M = A[A.mem & (A.truth != 'other')]; print('\nby kind'); print(M.groupby(['cls', 'truth']).agg(rows=('key', 'size'), tracks=('key', 'nunique'), never_hit=('hits', lambda s: (s == 0).mean()), share=('share', 'median'), looks=('looks', 'median')).round(2).to_string())
