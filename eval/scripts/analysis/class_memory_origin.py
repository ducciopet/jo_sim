#!/usr/bin/env python3
"""Where the class of the false STILL boxes kept in memory comes from (29/12). A false box (unmatched in e4, potentially dynamic, last object with a class more than 1.6 s ago) is followed back on its own track:
  born    the scans in which the object under the track carried the class: how many, on an annotated agent of that kind (right), of another kind, or on nothing
  left    the agent was there and is now > 1 m from the box (it walked away, the track stayed) or its annotation ended
  images  is the box now inside an image, and how far has it moved since the last evidence
usage (evaluation container): class_memory_origin.py <runs dir of an arm> <arm> <e4 json dir>"""
import sys; D, ARM, E = sys.argv[1:4]; sys.argv = ['x', D, ARM, E, '/dev/null']
from class_life import *
from class_life import _match
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/e4_{ARM}_{w.replace("_s", "_w")}.json'))['config']); run = f'{D}/{w}_r1/{ARM}_v2_coda{w}'; od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(run)[0]; zf = C.odom_ground_z(c.odom); p, gate, _ = C.joint_ignore(pr, ign, fr, od, zf, c)
    cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate); grid = make_grid(gt, cfg); raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != '']
    by = {int(t): (g[['x', 'y', 'l', 'w', 'yaw']].astype(float).to_numpy(), [GRP.get(q, 'other') for q in g['class']], g.track_id.to_numpy()) for t, g in raw.groupby('t_ns')}; TR, DE = grab(run, '/sins/tracker/tracks'), grab(run, '/sins/dbscan_detector/fused/detections3d'); at, ad = np.array(sorted(TR)), np.array(sorted(DE))
    st, odm, yolo, _ = read_cam(run); ot = np.array([x[0] for x in odm]); Tc = {k: np.asarray(m) for k in CAMS if yolo.get(k) and (m := chain(st, f'{k}_color_optical_frame')) is not None}; pick = lambda ts, t: int(ts[max(np.searchsorted(ts / 1e9, t + 1e-6, side='right') - 1, 0)]); H = {}; R = []
    for t in at:           # every scan: evidence of class under each track with a class
        T = TR[t]; X = DE.get(int(t)) or DE[pick(ad, t / 1e9)]; f = by.get(pick(fr, t / 1e9), (np.zeros((0, 5)), [], []))
        for i, cl, tid in zip(range(9999), T[2], T[3]):
            if not cl: continue
            x, y = T[0][i, :2]; k = [X[2][j] for j in np.flatnonzero(on(X[0], x, y, .3)) if X[2][j]]
            if not k: continue
            a = np.flatnonzero(on(f[0], x, y, .5)) if len(f[0]) else []; s = [j for j in a if f[1][j] == GRP[cl]]; h = H.setdefault(tid, []); h.append((t / 1e9, x, y, 'right' if s else 'other kind' if len(a) else 'nothing', f[2][s[0]] if s else -1))
    for t, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        P = gate(t, G, P); tt = pick(at, t); T = TR[tt]; f = by.get(pick(fr, t), (np.zeros((0, 5)), [], [])); ok = {j for _, j, _ in _match(G, P, c.match_dist)[0]}
        for j, u in enumerate(P):
            if j in ok or u[3] != 'potentially_dynamic': continue
            x, y = u[1:3]; h = [i for i in np.flatnonzero(on(T[0], x, y, .3)) if T[1][i] != 'static' and T[2][i]]
            if not h: continue
            i = min(h, key=lambda i: np.hypot(*(T[0][i, :2] - (x, y)))); e = [q for q in H.get(T[3][i], []) if q[0] <= t + .01]
            if e and t - e[-1][0] <= 1.6: continue
            v = [q[3] for q in e]; who = [q[4] for q in e if q[4] != -1]; z = zf[np.argmin(np.abs(zf[:, 0] - t)), 1] + .8; im = 0
            for k, m in Tc.items():
                q = np.linalg.inv(odm[int(np.argmin(np.abs(ot - t)))][1] @ m) @ np.array([x, y, z, 1]); fx, fy, cx, cy, WW, HH = CAMS[k]; im |= q[2] > .3 and 0 <= fx * q[0] / q[2] + cx < WW and 0 <= fy * q[1] / q[2] + cy < HH
            g = 'no agent of its kind' if not who else 'annotation ended' if who[-1] not in f[2] else 'agent now %s' % ('> 1 m away' if np.hypot(*(f[0][list(f[2]).index(who[-1])][:2] - (x, y))) > 1 else 'near')
            R.append(dict(w=w, tid=T[3][i], cls=GRP[T[2][i]], n=len(e), born='no evidence found' if not e else 'mostly right' if v.count('right') > len(v) / 2 else 'mostly nothing' if v.count('nothing') > len(v) / 2 else 'mixed / other kind', last=v[-1] if v else '-', left=g, ago=t - e[-1][0] if e else np.nan, moved=np.hypot(x - e[-1][1], y - e[-1][2]) if e else np.nan, image=bool(im), dist=float(C.robot_dist(pd.DataFrame(dict(t_ns=[int(t * 1e9)], x=[x], y=[y])), od)[0]), nothing=not len(f[0]) or not on(f[0], x, y).any()))
    return R
if __name__ == '__main__':
    pd.set_option('display.width', 230)
    with Pool(9) as P: A = pd.DataFrame(sum(P.map(one, W, chunksize=1), []))
    print(f'{ARM}: false still boxes on a class in memory: {len(A)}, on nothing {A.nothing.sum()}, tracks {A.groupby(["w", "tid"]).ngroups}'); print(A.groupby(['cls', 'born', 'left']).agg(rows=('w', 'size'), tracks=('tid', 'nunique'), in_image=('image', 'mean'), ago=('ago', 'median'), moved=('moved', 'median')).round(2).to_string())
    print('\nlast evidence:', A['last'].value_counts().to_dict(), '| age of the memory [s]', np.percentile(A.ago.dropna(), [25, 50, 75, 90]).round(1)); g = A.groupby(['w', 'tid', 'cls', 'born', 'left']).agg(rows=('w', 'size'), evidence=('n', 'max'), last=('last', 'first'), ago=('ago', 'max'), moved=('moved', 'median'), image=('image', 'mean'), dist=('dist', 'median')).sort_values('rows', ascending=False); print(g.head(20).round(2).to_string())
