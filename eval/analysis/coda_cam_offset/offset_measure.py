#!/usr/bin/env python3
"""CODa camera-to-LiDAR time offset, per window and camera (10/12/2026, user request after the teaser check).
Hypothesis c: an image stamped s shows the scene at s + c. For every c in -0.8..+0.8 s (0.02 steps), each CODa ground-truth
agent (pedestrian / vehicle) interpolated at s + c, with the robot pose (odometry) at s + c, is projected into the image and
compared with the YOLO detections of that image (best IoU, same group). The offset is the c with the highest mean IoU over the
MOVING agents (speed > 0.5 m/s; static ones carry no time information but are reported as a sanity check of the calibration).
phase 'extract': write JPEGs of the images to score + meta json into OUT/<win>_<cam>/ (host, NAS bags).
phase 'score'  : read OUT/<win>_<cam>/yolo.json (from yolo_boxes.py in the container) and print/save the curves.
usage: offset_measure.py extract|score <out dir> [windows...]"""
import sys, json, csv, collections
import numpy as np
from pathlib import Path
from rosbags.highlevel import AnyReader
W = Path('/mnt/nas-imperatore/datasets_SINS/derived/coda_windows')
phase, OUT = sys.argv[1], Path(sys.argv[2]); OUT.mkdir(parents=True, exist_ok=True)
WINS = sys.argv[3:] or sorted(p.name[:-7] for p in W.glob('*_gt.csv'))
CAMS = {'front_camera': '', 'stereo_camera': '_stereo'}
grp = lambda c: 'per' if c.lower() in ('pedestrian', 'person') else ('veh' if any(k in c.lower() for k in ('car', 'truck', 'bus', 'vehicle', 'van')) else None)
def T(p, q):
    x, y, z, w = q.x, q.y, q.z, q.w; M = np.eye(4)
    M[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    M[:3, 3] = [p.x, p.y, p.z]; return M
def interp_pose(od_t, od_M, t):
    i = int(np.clip(np.searchsorted(od_t, t), 1, len(od_t) - 1)); a, b = od_M[i - 1], od_M[i]
    s = np.clip((t - od_t[i - 1]) / max(1, od_t[i] - od_t[i - 1]), -1, 2)
    ya, yb = np.arctan2(a[1, 0], a[0, 0]), np.arctan2(b[1, 0], b[0, 0]); dy = (yb - ya + np.pi) % (2 * np.pi) - np.pi
    M = a.copy(); M[:3, 3] = a[:3, 3] + s * (b[:3, 3] - a[:3, 3]); yw = ya + s * dy
    c, sn = np.cos(yw), np.sin(yw); R0 = np.array([[np.cos(ya), -np.sin(ya), 0], [np.sin(ya), np.cos(ya), 0], [0, 0, 1]])
    M[:3, :3] = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]]) @ R0.T @ a[:3, :3]; return M
def load_window(win, cam):
    bag = W / f'{win}{CAMS[cam]}'
    if not bag.exists(): return None
    tf, K, imgs = {}, None, []
    with AnyReader([W / win, bag] if CAMS[cam] else [W / win]) as r:
        for c, t, raw in r.messages([c for c in r.connections if c.topic == '/tf_static']):
            for x in r.deserialize(raw, c.msgtype).transforms: tf[(x.header.frame_id, x.child_frame_id)] = T(x.transform.translation, x.transform.rotation)
        con = [c for c in r.connections if c.topic in (f'/{cam}/camera/color/camera_info', f'/{cam}/camera/color/image_raw')]
        if not any(c.topic.endswith('image_raw') for c in con): return None
        for c, t, raw in r.messages(con):
            m = r.deserialize(raw, c.msgtype); s = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            if c.topic.endswith('info'): K = np.array(m.k).reshape(3, 3); continue
            imgs.append((s, m))
    if (cam + '_depth_optical_frame', cam + '_color_optical_frame') not in tf: return None
    Tbc = tf[('base_link', 'velodyne')] @ tf[('velodyne', cam + '_depth_optical_frame')] @ tf[(cam + '_depth_optical_frame', cam + '_color_optical_frame')]
    od_t, od_M = [], []
    with AnyReader([W / f'{win}_odom']) as r:
        for c, t, raw in r.messages([c for c in r.connections if c.topic == '/odometry/filtered']):
            m = r.deserialize(raw, c.msgtype); od_t.append(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec); od_M.append(T(m.pose.pose.position, m.pose.pose.orientation))
    G = collections.defaultdict(list)
    for g in csv.DictReader(open(W / f'{win}_gt.csv')):
        if int(g['track_id']) >= 0 and grp(g['class']):
            G[int(g['track_id'])].append((int(g['t_ns']), float(g['x']), float(g['y']), float(g['z']), float(g['l']), float(g['w']), float(g['h']), float(g['yaw']), grp(g['class'])))
    G = {k: sorted(v) for k, v in G.items() if len(v) >= 3}
    return dict(Tbc=Tbc, K=K, imgs=imgs, od_t=np.array(od_t), od_M=od_M, G=G)
def gt_at(track, t):
    ts = np.array([r[0] for r in track])
    if t < ts[0] or t > ts[-1]: return None
    i = int(np.clip(np.searchsorted(ts, t), 1, len(ts) - 1)); a, b = track[i - 1], track[i]
    if b[0] - a[0] > 0.3e9: return None
    s = (t - a[0]) / max(1, b[0] - a[0]); p = [a[k] + s * (b[k] - a[k]) for k in (1, 2, 3)]
    j0, j1 = max(0, i - 3), min(len(track) - 1, i + 2); v = np.hypot(track[j1][1] - track[j0][1], track[j1][2] - track[j0][2]) / max(1e-3, (track[j1][0] - track[j0][0]) / 1e9)
    return p + [a[4], a[5], a[6], a[7], a[8], v]
def box2d(g, Tcw, K, w, h):
    x, y, z, l, wd, hh, yaw = g[:7]; c, s = np.cos(yaw), np.sin(yaw)
    C = np.array([[x + c * a - s * e, y + s * a + c * e, z + f] for a in (-l/2, l/2) for e in (-wd/2, wd/2) for f in (-hh/2, hh/2)])
    X = (Tcw @ np.c_[C, np.ones(8)].T).T[:, :3]
    if (X[:, 2] < 1.0).any(): return None
    u = (K @ X.T).T; u = u[:, :2] / u[:, 2:]
    b = [u[:, 0].min(), u[:, 1].min(), u[:, 0].max(), u[:, 1].max()]
    if b[0] < 2 or b[1] < 2 or b[2] > w - 2 or b[3] > h - 2: return None     # cut by the image border: no reliable box
    return b
def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1])); i = ix * iy
    return i / max(1e-6, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i)
CS = np.round(np.arange(-0.8, 0.8001, 0.02), 2)
for win in WINS:
    for cam in CAMS:
        D = OUT / f'{win}_{cam}'
        if phase == 'extract':
            if (D / 'meta.json').exists(): continue
            L = load_window(win, cam)
            if L is None: continue
            D.mkdir(exist_ok=True); keep = []
            from PIL import Image
            for k, (s, m) in enumerate(L['imgs']):
                # images with a moving GT agent within 25 m in front (any c): every 2nd such image
                Pw = interp_pose(L['od_t'], L['od_M'], s); Pi = np.linalg.inv(Pw)
                mov = False
                for tr in L['G'].values():
                    g = gt_at(tr, s)
                    if g and g[-1] > 0.5:
                        q = Pi @ np.array([g[0], g[1], g[2], 1])
                        if 2 < q[0] < 25 and abs(q[1]) < q[0]: mov = True; break
                if not mov or k % 2: continue
                a = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, -1)[..., :3]
                if m.encoding.startswith('bgr'): a = a[..., ::-1]
                Image.fromarray(a).save(D / f'{s}.jpg', quality=88); keep.append(s)
            json.dump(dict(win=win, cam=cam, stamps=keep, w=int(L['imgs'][0][1].width), h=int(L['imgs'][0][1].height)), open(D / 'meta.json', 'w'))
            print(win, cam, len(keep), 'images', flush=True)
        else:
            if not (D / 'yolo.json').exists(): continue
            L = load_window(win, cam); M = json.load(open(D / 'meta.json')); Y = json.load(open(D / 'yolo.json'))
            curve = {'mov': np.zeros(len(CS)), 'nmov': np.zeros(len(CS)), 'sta': np.zeros(len(CS)), 'nsta': np.zeros(len(CS))}
            for s in M['stamps']:
                dets = Y.get(str(s), [])
                for ci, c in enumerate(CS):
                    t = s + c * 1e9; Tcw = np.linalg.inv(interp_pose(L['od_t'], L['od_M'], t) @ L['Tbc'])
                    for tr in L['G'].values():
                        g = gt_at(tr, t)
                        if g is None: continue
                        b = box2d(g, Tcw, L['K'], M['w'], M['h'])
                        if b is None or (b[3] - b[1]) < 25: continue
                        best = max((iou(b, d[:4]) for d in dets if d[4] == g[7]), default=0.0)
                        key = 'mov' if g[-1] > 0.5 else 'sta'; curve[key][ci] += best; curve['n' + key][ci] += 1
            mv = curve['mov'] / np.maximum(1, curve['nmov']); st = curve['sta'] / np.maximum(1, curve['nsta'])
            i = int(np.argmax(mv)); res = dict(win=win, cam=cam, offset_s=float(CS[i]), iou_best=float(mv[i]), iou_at0=float(mv[list(CS).index(0.0)]),
                                                 n_moving_pairs=int(curve['nmov'][i]), static_iou_at0=float(st[list(CS).index(0.0)]), static_best_c=float(CS[int(np.argmax(st))]),
                                                 curve_moving={str(c): round(float(v), 4) for c, v in zip(CS, mv)})
            json.dump(res, open(D / 'result.json', 'w'), indent=1)
            print(f"{win:10s} {cam:14s} offset {res['offset_s']:+.2f} s  IoU moving {res['iou_at0']:.3f} at 0 -> {res['iou_best']:.3f}  (n {res['n_moving_pairs']}); static IoU at 0 {res['static_iou_at0']:.3f}, static best c {res['static_best_c']:+.2f}", flush=True)
