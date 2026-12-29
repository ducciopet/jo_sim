#!/usr/bin/env python3
"""Life of the YOLO class on the annotated agents (29/12), recorded complete runs, nothing replayed. Every agent row scored by e4 (missed rows counted as in the score) is followed along the chain:
  image    does its annotated box fall in a camera image (centre inside, >= 12 px wide, nearest YOLO frame within 0.12 s, pose of the image's instant)
  yolo     a 2D box of a movable class with IoU >= 0.3 with the projected box; right = same group (person / bike / vehicle)
  object   a fused 3D object on the agent (centre within 0.5 m or box + 0.3 m holding it), and whether it carries a movable class in this scan
  track    a published track on it, and whether it holds a movable class
For a missed agent whose track is called static (it has no class, else it would be potentially dynamic) the first broken link, and whether some track on that agent had held a class before (lost) or not (never).
usage (evaluation container): class_life.py <runs dir of an arm> <arm> <e4 json dir> <out csv.gz>"""
import argparse, glob, json, os, re, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); D, ARM, E, OUT = sys.argv[1:5]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis'), str(J / 'eval/diagnostics/dpd_study')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from vehicle_box_live2 import read
from cam_funnel import CAMS, chain, mat, iou, read as read_cam
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry, stamp_ns, yaw_from_quat
GRP = {'person': 'person', 'bicycle': 'bike', 'motorbike': 'bike', 'motorcycle': 'bike', 'car': 'vehicle', 'truck': 'vehicle', 'bus': 'vehicle', 'Pedestrian': 'person', 'Bike': 'bike', 'Scooter': 'bike', 'Motorcycle': 'bike'}
if os.environ.get('FRONT_CALIB'):      # runs on the windows of coda_front_calib.py: the pose is in the run's /tf_static, focal length and centre are not (29/12)
    import yaml; CAMS = {**CAMS, 'front_camera': (*yaml.safe_load(open(os.environ['FRONT_CALIB']))['K'], 960, 540)}
W = os.environ.get('WINDOWS', '0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1').split()
def grab(run, topic):     # per stamp: boxes (x y l w yaw), first label, movable class ('' if none), id
    R = {}
    for m in read(run, topic):
        d = m.detections; R[stamp_ns(m.header)] = (np.array([(q.bbox.center.position.x, q.bbox.center.position.y, q.bbox.size.x, q.bbox.size.y, yaw_from_quat(q.bbox.center.orientation)) for q in d], float).reshape(-1, 5),
            [q.results[0].hypothesis.class_id if q.results else '' for q in d], [q.results[1].hypothesis.class_id if len(q.results) > 1 and q.results[1].hypothesis.class_id in GRP else '' for q in d], [q.id for q in d])
    return R
def on(B, x, y, r=.5):
    if not len(B): return np.zeros(0, bool)
    dx, dy = x - B[:, 0], y - B[:, 1]; c, s = np.cos(B[:, 4]), np.sin(B[:, 4]); return (np.hypot(dx, dy) <= r) | ((np.abs(c * dx + s * dy) <= B[:, 2] / 2 + .3) & (np.abs(-s * dx + c * dy) <= B[:, 3] / 2 + .3))
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/e4_{ARM}_{w.replace("_s", "_w")}.json'))['config']); run = f'{D}/{w}_r1/{ARM}_v2_coda{w}'
    od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(run)[0]; p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c); cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate); M = evaluate(gt, p, cfg); grid = make_grid(gt, cfg)
    raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != '']; num = 'x y z l w h yaw range npts'.split(); raw[num] = raw[num].astype(float); A = {(int(q.t_ns), int(q.track_id)): q for q in raw.itertuples()}; byid = {}
    for (u, v), q in A.items(): byid.setdefault(v, []).append((u, q))
    TR, DE = grab(run, '/sins/tracker/tracks'), grab(run, '/sins/dbscan_detector/fused/detections3d'); o = pr[pr.l.notna()]; PB = {int(t): g[['x', 'y', 'l', 'w', 'yaw']].to_numpy(float) for t, g in o.groupby('t_ns')}; at = {'t': np.array(sorted(TR)), 'd': np.array(sorted(DE)), 'p': np.unique(pr.t_ns)}
    st, odm, yolo, _ = read_cam(run); ot = np.array([x[0] for x in odm]); Tc = {k: chain(st, f'{k}_color_optical_frame') for k in CAMS}; ys = {k: np.array(sorted(yolo[k]), np.int64) for k in CAMS if yolo.get(k)}
    pick = lambda ts, t: int(ts[max(np.searchsorted(ts / 1e9, t + 1e-6, side='right') - 1, 0)])
    def look(a, t):       # (cameras holding it, best IoU, class of the best, a camera had a frame)
        n = 0; b = (0., ''); fr_ = False; e = [(i, j, k) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]; cy, sy = np.cos(a.yaw), np.sin(a.yaw)
        X = np.array([[a.x + i * a.l / 2 * cy - j * a.w / 2 * sy, a.y + i * a.l / 2 * sy + j * a.w / 2 * cy, a.z + k * a.h / 2, 1] for i, j, k in e] + [[a.x, a.y, a.z, 1]])
        for k, ts in ys.items():
            s = ts[np.argmin(np.abs(ts - t * 1e9))]
            if Tc[k] is None or abs(s - t * 1e9) > 1.2e8: continue
            fr_ = True; fx, fy, cx, cyy, WW, HH = CAMS[k]; P = (np.linalg.inv(odm[int(np.argmin(np.abs(ot - s / 1e9)))][1] @ Tc[k]) @ X.T).T[:, :3]
            if (P[:, 2] < .3).any(): continue
            u, v = fx * P[:, 0] / P[:, 2] + cx, fy * P[:, 1] / P[:, 2] + cyy
            if not (0 <= u[-1] < WW and 0 <= v[-1] < HH): continue
            g = (max(u.min(), 0), max(v.min(), 0), min(u.max(), WW), min(v.max(), HH))
            if g[2] - g[0] < 12: continue
            n += 1
            for q in yolo[k][s]:
                if q[4] in GRP: b = max(b, (iou(g, (q[0] - q[2] / 2, q[1] - q[3] / 2, q[0] + q[2] / 2, q[1] + q[3] / 2)), q[4]))
        return n, b[0], b[1], fr_
    R = []; had = {}; lastseen = {}; lastobj = {}
    for t, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        P = gate(t, G, P); mg = {i for i, _, _ in _match(G, P, c.match_dist)[0]}; f = pick(fr, t); tt = pick(at['t'], t)
        for i, g in enumerate(G):
            a = A.get((f, int(g[0])))
            x, y = g[1:3]; k = int(g[0])
            if a is None: a = min(byid[k], key=lambda q: abs(q[0] - f))[1]     # not annotated in this scan: its nearest annotation (the scorer interpolates)
            T, X = TR[tt], DE[pick(at['d'], t)]; h, d = np.flatnonzero(on(T[0], x, y)), np.flatnonzero(on(X[0], x, y)); n, io, yc, fr_ = look(a, t); grp = GRP.get(a[raw.columns.get_loc('class') + 1], 'other')
            seen = io >= .3; tc = [(T[2][j], T[3][j]) for j in h if T[2][j]]; dc = [X[2][j] for j in d if X[2][j]]
            if seen: lastseen.setdefault(k, []).append(t)
            if dc: lastobj.setdefault(k, []).append(t)
            B = PB.get(pick(at['p'], t), np.zeros((0, 5))); shared = bool(len(B)) and bool((on(B, x, y, 1.)).any()); static = any(T[1][j] == 'static' for j in h)
            prev = had.get(k)
            R.append(dict(w=w, t=round(t - grid[0], 1), t_ns=f, ann=int(a.t_ns), id=k, state=g[3], grp=grp, rng=a.range, npts=int(a.npts), fov=str(a.in_fov) == 'True', missed=i not in mg, imgs=n, frame=fr_, iou=round(io, 2), ycls=yc if seen else '', right=seen and GRP[yc] == grp, ndet=len(d), dcls=dc[0] if dc else '', ntrk=len(h), tcls=tc[0][0] if tc else '', tid=T[3][h[0]] if len(h) else '', shared=shared, static=static,
                since=np.nan if prev is None else round(t - prev[0], 1), same=prev is not None and prev[1] in [T[3][j] for j in h], pcls=prev[2] if prev else '', seen_before=len(lastseen.get(k, [])), obj_before=len(lastobj.get(k, []))))
            if tc: had[k] = (t, tc[0][1], tc[0][0])
    miss = sum(r['missed'] for r in R); assert miss == M.fn, (w, miss, M.fn); return R, dict(w=w, gt=M.num_gt, fp=M.fp, fn=M.fn, idsw=M.idsw)
def link(r):              # first broken link of a missed agent
    if r.shared: return 'a other box on it'
    if not r.static and not r.ntrk: return 'b no track'
    if r.tcls: return 'c class held, not published'
    if not r.imgs: return 'd outside the images'
    if not r.ycls: return 'e YOLO does not see it'
    if not r.dcls: return 'f seen, object without class'
    return 'g object with class, track without'
if __name__ == '__main__':
    pd.set_option('display.width', 230); pd.set_option('display.max_rows', 300)
    with Pool(9) as P: r = P.map(one, W, chunksize=1)
    A = pd.DataFrame(sum((x[0] for x in r), [])); T = pd.DataFrame([x[1] for x in r]); N = T['gt'].sum(); print(f'{ARM}: rows {len(A)} of {N}, fp {T.fp.sum()} fn {T.fn.sum()} idsw {T.idsw.sum()}, errors {T[["fp", "fn", "idsw"]].sum().sum()}')
    A['link'] = np.where(A.missed, A.apply(link, axis=1), 'found'); A['before'] = np.where(A.since.isna(), 'never', 'lost'); A.to_csv(OUT, index=False)
    F = A[A.missed]; pt = lambda s: (100 * s / N).round(2)
    print('\n1. missed rows by first broken link (state)'); print(F.groupby(['link', 'state']).size().unstack(fill_value=0).assign(points=lambda q: pt(q.sum(axis=1))).to_string())
    print('\n2. the same without class (d-g): had some track on it held a class before?'); G = F[F.link.str[0].isin(list('defg'))]; print(G.groupby(['state', 'before', 'link']).size().unstack(fill_value=0).assign(all=lambda q: q.sum(axis=1)).to_string())
    print('\n3. lost: same track cleared, or another track now'); print(G[G.before == 'lost'].groupby(['state', 'same']).agg(rows=('id', 'size'), agents=('id', 'nunique'), since_median=('since', 'median')).to_string())
    print('\n4. by window and kind'); print(G.groupby(['w', 'grp', 'state', 'before']).agg(rows=('id', 'size'), agents=('id', 'nunique')).to_string())
    I = A[(A.imgs > 0) & (A.npts >= 10) & A.grp.ne('other')]; I = I.assign(rb=pd.cut(I.rng, [0, 5, 10, 15, 20, 26])); print('\n5. agents in an image (>= 10 LiDAR points), share of rows: YOLO sees it / right group | object with class given seen | track with class given seen')
    q = I.groupby(['grp', 'state', 'rb'], observed=True).agg(rows=('id', 'size'), seen=('ycls', lambda s: (s != '').mean()), right=('right', 'mean')); s = I[I.ycls != ''].groupby(['grp', 'state', 'rb'], observed=True).agg(obj=('dcls', lambda s: (s != '').mean()), trk=('tcls', lambda s: (s != '').mean())); print(q.join(s).round(2).to_string())
    g = G.groupby(['w', 'id', 'grp', 'state']).agg(rows=('link', 'size'), npts=('npts', 'median'), rng=('rng', 'median'), before=('before', lambda s: (s == 'lost').mean()), link=('link', lambda s: s.value_counts().index[0]), share=('link', lambda s: s.value_counts(normalize=True).iloc[0])).sort_values('rows', ascending=False); print(f'\n6. {len(g)} agents without class; the worst 25 hold {g.rows.head(25).sum()} of {g.rows.sum()}'); print(g.head(25).round(2).to_string())
