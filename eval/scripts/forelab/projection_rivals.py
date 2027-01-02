#!/usr/bin/env python3
"""Instants at which a track takes the class person by projection (class_start.py, starts.csv): the 3D boxes projected again on the YOLO boxes of the same run, as the tracker's pixelCandidates does (8 corners, IoU).
For the YOLO box taken: IoU and range of the object that takes it, and of the rivals that also reach the tracker's minimum IoU 0.2. Good starts (on a person) against bad ones. Also the mask of every detection of the run.
usage (evaluation container): projection_rivals.py <run> ..."""
import os, sys; from pathlib import Path; from collections import Counter; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); RUNS = sys.argv[1:]
import numpy as np, pandas as pd, rosbag2_py; from rclpy.serialization import deserialize_message; from rosidl_runtime_py.utilities import get_message; from scipy.spatial.transform import Rotation as Q
def read(bag, topics):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', '')); ty = {t.name: t.type for t in r.get_all_topics_and_types()}; r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next(): n, b, t = r.read_next(); yield n, deserialize_message(b, get_message(ty[n])), t
sec = lambda s: s.sec + s.nanosec * 1e-9
def mat(t): M = np.eye(4); q = t.rotation; M[:3, :3] = Q.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); M[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]; return M
def one(run):
    bag = f'bags/forelab_loq/runs/{run}_forelab_moving'; info = next(m for _, m, _ in read('bags/forelab_loq/forelab_moving', ['/front_camera/camera/color/camera_info'])); par, dyn, D, Y, masks = {}, {}, {}, [], Counter()
    for n, m, _ in read(bag, ['/tf', '/tf_static', '/sins/dbscan_detector/fused/detections3d', '/yolo_seg_track/front_camera/detections']):
        if n in ('/tf', '/tf_static'):
            for t in m.transforms:
                if n == '/tf_static': par[t.child_frame_id] = (t.header.frame_id, mat(t.transform))
                else: dyn.setdefault(t.child_frame_id, [t.header.frame_id, [], []]); dyn[t.child_frame_id][1].append(sec(t.header.stamp)); dyn[t.child_frame_id][2].append(mat(t.transform))
        elif 'yolo' in n: Y.append((sec(m.header.stamp), [(d.bbox.center.position.x - d.bbox.size_x / 2, d.bbox.center.position.y - d.bbox.size_y / 2, d.bbox.center.position.x + d.bbox.size_x / 2, d.bbox.center.position.y + d.bbox.size_y / 2, d.results[0].hypothesis.class_id) for d in m.detections if d.results]))
        else:
            D[round(sec(m.header.stamp), 3)] = m; masks.update(d.results[0].hypothesis.class_id if d.results else '-' for d in m.detections); G = m.header.frame_id
    yt = np.array([y[0] for y in Y]); fx, cx, fy, cy = info.k[0], info.k[2], info.k[4], info.k[5]; W, H = info.width, info.height; dt = {k: np.array(v[1]) for k, v in dyn.items()}
    def pose(t):
        f = 'front_camera_refined' if 'front_camera_refined' in par or 'front_camera_refined' in dyn else info.header.frame_id; M = np.eye(4); miss['frame ' + f] += 1
        while f != G:
            if f in par: p, X = par[f]
            elif f in dyn: p = dyn[f][0]; X = dyn[f][2][int(np.abs(dt[f] - t).argmin())]
            else: return None
            M = X @ M; f = p
        return np.linalg.inv(M)
    st = pd.read_csv('eval/results/dev/class_start_1jan/starts.csv'); st = st[(st.run == f'{run}_forelab_moving') & (st.route == 'projection')]; ts = np.array(sorted(D)); R = []; miss = Counter()
    for _, r in st.iterrows():
        m = D[ts[np.abs(ts - r.t).argmin()]]; k = np.searchsorted(yt, r.t + .02) - 1
        if k < 0 or r.t - yt[k] > .5: miss['no yolo'] += 1; continue
        T = pose(yt[k])
        if T is None: miss['no pose'] += 1; continue
        B = []
        for d in m.detections:
            c, q, s = d.bbox.center.position, d.bbox.center.orientation, d.bbox.size; X = (Q.from_quat([q.x, q.y, q.z, q.w]).as_matrix() @ (np.array([[a, b, e] for a in (-.5, .5) for b in (-.5, .5) for e in (-.5, .5)]) * [s.x, s.y, s.z]).T).T + [c.x, c.y, c.z]; p = (T[:3, :3] @ X.T).T + T[:3, 3]
            own = len(d.results) > 1 and d.results[1].hypothesis.class_id == 'person'
            if p[:, 2].min() <= 1e-3: B.append(None); continue
            u, v = fx * p[:, 0] / p[:, 2] + cx, fy * p[:, 1] / p[:, 2] + cy; B.append((u.min(), v.min(), u.max(), v.max(), p[:, 2].mean(), s.z, c.x, c.y, own))
        def iou(a, b): i = max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(0, min(a[3], b[3]) - max(a[1], b[1])); return i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i + 1e-9)
        me = min((i for i, b in enumerate(B) if b), key=lambda i: np.hypot(B[i][6] - r.ox, B[i][7] - r.oy)); c = [(iou(B[me], y), y) for y in Y[k][1] if y[4] == 'person']
        if not c or max(c, key=lambda x: x[0])[0] < .2: miss['IoU under 0.2 here, ' + r.kind] += 1; continue
        io, y = max(c, key=lambda x: x[0]); riv = [(iou(b, y), b) for i, b in enumerate(B) if b and i != me]; riv = [x for x in riv if x[0] >= .2]; n = min(riv, key=lambda x: x[1][4]) if riv else None
        R.append(dict(run=run, t=r.t, id=r.id, kind=r.kind, rows=r.rows, d=r.d, iou=io, range=B[me][4], height=B[me][5], yh=y[3] - y[1], implied=(y[3] - y[1]) * B[me][4] / fy, implied_w=(y[2] - y[0]) * B[me][4] / fx, cut=(y[1] < 3) + 2 * (y[3] > H - 3) + 4 * (y[0] < 3 or y[2] > W - 3), rivals=len(riv), rnear=n[1][4] if n else np.nan, riou=n[0] if n else np.nan, rclass=n[1][8] if n else False))
    return pd.DataFrame(R), masks, miss
if __name__ == '__main__':
    with Pool(3) as P: Z = P.map(one, RUNS, chunksize=1)
    D = pd.concat([z[0] for z in Z], ignore_index=True); D.to_csv('eval/results/dev/class_start_1jan/rivals.csv', index=False); print('masks of all detections', sum((z[1] for z in Z), Counter())); print('left out', sum((z[2] for z in Z), Counter())); pd.set_option('display.width', 220)
    D['rival'] = np.where(D.rivals == 0, 'none', np.where(D.rnear < D.range - .3, 'a rival at least 0.3 m nearer', 'rivals, none nearer')); print(D.groupby(['kind', 'rival']).rows.agg(['size', 'sum']).to_string()); print('with a rival already called person by the camera points', D.groupby('kind').rclass.sum().to_dict())
    print(D.groupby('kind')[['iou', 'riou', 'range', 'height', 'implied', 'implied_w', 'd']].quantile([.1, .25, .5, .75, .9]).round(2).to_string()); print('YOLO box cut by the image edge', D.groupby('kind').cut.apply(lambda x: (x > 0).mean().round(2)).to_dict()); print('range', pd.crosstab(D.kind, pd.cut(D.range, [0, 3, 5, 8, 12, 99])).to_string())
