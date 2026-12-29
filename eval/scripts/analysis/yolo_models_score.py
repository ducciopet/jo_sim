#!/usr/bin/env python3
"""What each YOLO model of yolo_models_run.py finds of the annotated agents of the dev windows (29/12). An agent counts in an image if its centre is inside, its projected box is >= 12 px wide, it is within 20 m of the robot and holds >= 1 LiDAR point; the pose is the one of the image's instant, the annotation the nearest in time (<= 0.12 s).
  found   a box of any movable class with IoU >= 0.3 with the projected agent (as class_life.py), one box per agent, best first     right   of the same kind (person / bike with scooters / vehicle / horse)
  false   a kept box with IoU < 0.1 with every annotated agent, at any range, and wider than 12 px: annotations are not complete far away, so compare models, do not read it as a rate
Two readings: the thresholds SINS uses (0.5, bicycle 0.3; the new class 0.5 or 0.3), and each model at the confidence that gives as many false boxes as the present model there.
usage (evaluation container): yolo_models_score.py <dir of csv.gz> <windows dir> <runs dir CR> <out txt>"""
import sys, glob, os; from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis'), str(J / 'eval/diagnostics/dpd_study')]; O, D, R = sys.argv[1:4]
import numpy as np, pandas as pd; from multiprocessing import Pool
from cam_funnel import CAMS, chain, read as read_cam
G = {'person': 'person', 'Pedestrian': 'person', 'bicycle': 'bike', 'motorcycle': 'bike', 'kick scooter': 'bike', 'Bike': 'bike', 'Scooter': 'bike', 'Motorcycle': 'bike', 'car': 'vehicle', 'bus': 'vehicle', 'truck': 'vehicle', 'horse': 'horse', 'Horse': 'horse', 'dog': 'animal', 'cat': 'animal'}
import yaml, front_calib_check as FC
CAL = yaml.safe_load(open(J / 'eval/results/dev/front_calib_29dec/front_calib.yaml')) if os.environ.get('CALIB', '1') == '1' else None      # CALIB=0: the front camera as in CODa's files, images at their stamp
DT = {'0_s1': -.14, '0_s2': -.18, '0_s3': -.16, '10_s1': -.02, '10_s2': -.08, '10_s3': -.12, '10_s4': -.14, '10_s5': -.06}      # s, front images against their stamp (front_calib_joint.py)
def ious(b, B): x = np.maximum(0, np.minimum(b[2], B[:, 2]) - np.maximum(b[0], B[:, 0])) * np.maximum(0, np.minimum(b[3], B[:, 3]) - np.maximum(b[1], B[:, 1])); return x / np.maximum((b[2] - b[0]) * (b[3] - b[1]) + (B[:, 2] - B[:, 0]) * (B[:, 3] - B[:, 1]) - x, 1e-6)
def agents(w):            # image -> projected agents
    g = pd.read_csv(f'{D}/coda{w}_gt.csv', keep_default_na=False); g = g[g['class'] != '']; n = 'x y z l w h yaw range npts'.split(); g[n] = g[n].astype(float); ft = np.unique(g.t_ns.to_numpy(np.int64)); by = dict(list(g.groupby('t_ns'))); st, odm, _, _ = read_cam(f'{R}/{w}_r1/CR_v2_coda{w}'); ot = np.array([x[0] for x in odm]); out = {}; TC = {}; KK = {}
    for cam in CAMS:
        b = f'{D}/coda{w}' + ('' if cam[0] == 'f' else '_stereo_tc' if w.startswith('10') else '_stereo'); q = FC.msgs(b, f'/{cam}/camera/color/camera_info', FC.CameraInfo, lambda k: k == 1)
        if q: k = next(iter(q.values())).k; KK[cam] = (k[0], k[4], k[2], k[5], *CAMS[cam][4:]); TC[cam] = chain(st, f'{cam}_color_optical_frame')
    if CAL and 'front_camera' in KK: KK['front_camera'] = (*CAL['K'], 960, 540); TC['front_camera'] = chain(st, 'velodyne') @ np.array(CAL['velodyne_T_camera']).reshape(4, 4)
    e = np.array([(i, j, k) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)] + [(0, 0, 0)], float) / 2
    for p in glob.glob(f'{O}/../img/{w}__*.png'):
        im = os.path.basename(p)[:-4]; _, cam, t = im.split('__'); t = int(t) + (int(1e9 * DT.get(w, 0)) if CAL and cam[0] == 'f' else 0); f = int(ft[np.argmin(np.abs(ft - t))]); T = TC.get(cam)
        if abs(f - t) > 1.2e8 or T is None: continue
        M = np.linalg.inv(odm[int(np.argmin(np.abs(ot - t / 1e9)))][1] @ T); fx, fy, cx, cy, W, H = KK[cam]; L = []
        for a in by[f].itertuples():
            c, s = np.cos(a.yaw), np.sin(a.yaw); q = e * (a.l, a.w, a.h); X = np.c_[a.x + q[:, 0] * c - q[:, 1] * s, a.y + q[:, 0] * s + q[:, 1] * c, a.z + q[:, 2], np.ones(9)] @ M.T
            if (X[:, 2] < .3).any(): continue
            u, v = fx * X[:, 0] / X[:, 2] + cx, fy * X[:, 1] / X[:, 2] + cy; b = (max(u[:8].min(), 0), max(v[:8].min(), 0), min(u[:8].max(), W), min(v[:8].max(), H))
            if b[2] - b[0] <= 0 or b[3] - b[1] <= 0: continue
            L.append((*b, a._asdict().get('_3', ''), int(a.track_id), a.state if hasattr(a, 'state') else '', a.range, a.npts, 0 <= u[8] < W and 0 <= v[8] < H and b[2] - b[0] >= 12, g.at[a.Index, 'class']))
        out[im] = L
    return out
def score(Q, A):          # detections already thresholded: per agent row found / right, and false boxes
    rows = []; fp = 0; fc = {}; d = dict(list(Q.groupby('image')))
    for im, L in A.items():
        q = d.get(im); B = q[['x0', 'y0', 'x1', 'y1']].to_numpy() if q is not None else np.zeros((0, 4)); cl = list(q.cls) if q is not None else []; GB = np.array([a[:4] for a in L]).reshape(-1, 4); I = np.array([ious(b, GB) for b in B]).reshape(len(B), len(GB)); hit = {}; used = set()
        for i, j in sorted(zip(*np.nonzero(I >= .3)), key=lambda x: -I[x]):
            if i not in used and j not in hit: hit[j] = i; used.add(i)
        for j, a in enumerate(L):
            if a[9] and a[7] <= 20 and a[8] >= 1: rows.append((im.split('__')[0], a[5], a[10], j in hit, j in hit and G[cl[hit[j]]] == G.get(a[10], 'vehicle')))
        for i in range(len(B)):
            if B[i, 2] - B[i, 0] >= 12 and (not len(GB) or I[i].max() < .1): fp += 1; fc[cl[i]] = fc.get(cl[i], 0) + 1
    return pd.DataFrame(rows, columns='w id cls found right'.split()), fp, fc
def cut(q, k=1., sc=.5): return q[q.conf >= k * q.cls.map({'bicycle': .3, 'kick scooter': sc}).fillna(.5)]
def model(x):
    m, sc = x; q = pd.read_csv(f'{O}/{m}.csv.gz'); r = {'SINS': score(cut(q, 1., sc), A)}
    if BASE and m != 'yolo26s-seg':      # one factor on all thresholds, bisection to the base's false boxes
        lo, hi = .5, 2.
        for _ in range(9): k = (lo * hi) ** .5; f = score(cut(q, k, sc), A)[1]; lo, hi = (k, hi) if f > BASE else (lo, k)
        r[f'same false x{hi:.2f}'] = score(cut(q, hi, sc), A)
    return m + (f' (scooter {sc})' if 'yoloe' in m else ''), r
if __name__ == '__main__':
    pd.set_option('display.width', 220); BASE = None
    with Pool(9) as P: A = {k: v for d in P.map(agents, '0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1'.split(), chunksize=1) for k, v in d.items()}
    BASE = model(('yolo26s-seg', .5))[1]['SINS'][1]; M = sorted(os.path.basename(p)[:-7] for p in glob.glob(f'{O}/*.csv.gz')); print(len(A), 'images')
    with Pool(9) as P: Z = P.map(model, [(m, s) for m in M for s in ((.5, .3) if 'yoloe' in m else (.5,))], chunksize=1)
    C = ['Pedestrian', 'Bike', 'Scooter', 'Horse']; T = []
    for m, r in Z:
        for v, (q, fp, fc) in r.items():
            q['c'] = q.cls.where(q.cls.isin(C), 'Vehicle/other'); s = q.groupby('c').found.mean().round(3).to_dict(); T.append(dict(model=m, view=v, false=fp, found=round(q.found.mean(), 3), right=round(q.right.mean(), 3), **s))
    n = Z[0][1]['SINS'][0]; print('agent rows:', n.c.value_counts().to_dict()); print(pd.DataFrame(T).sort_values('view', key=lambda s: s != 'SINS', kind='stable').to_string(index=False))
    print('\nfalse boxes by class at the SINS thresholds'); print(pd.DataFrame({m: r['SINS'][2] for m, r in Z}).fillna(0).astype(int).T.to_string())
    print('\nfound per agent (>= 10 images), model against the present one: agents better by > 0.1 | worse by > 0.1'); b = dict(Z)['yolo26s-seg']['SINS'][0].groupby(['w', 'id']).found.agg(['mean', 'size']); b = b[b['size'] >= 10]
    for m, r in Z: d = r['SINS'][0].groupby(['w', 'id']).found.mean().reindex(b.index) - b['mean']; print(f'  {m}: {(d > .1).sum()} | {(d < -.1).sum()} of {len(b)}')
