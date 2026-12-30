#!/usr/bin/env python3
"""Inputs of EagerMOT / EMMC / DeepFusionMOT on the 14 CODa windows with the corrected front camera: the saved in_coda<w>.json with only K and
T_cam_odom replaced (3D and 2D boxes unchanged: the 2D ones come from the image alone). T_odom_velodyne(t) is recovered from the old T_cam_odom and
the old static transforms, read from the original bag. Check printed: people detected in 3D (score > 0.3, 1-15 m ahead, centre in the image) whose
projected centre falls inside a 2D person box, and median |du| to the nearest 2D box centre, with the old and the new camera.
usage: frontcal_inputs.py <windows dir> <front_calib.yaml> <out dir>   -> <out>/{em,mc}/in_coda<w>.json"""
import json, sys, yaml, numpy as np; from pathlib import Path; from rosbags.highlevel import AnyReader; from rosbags.typesys import Stores, get_typestore
D, Y, O = Path(sys.argv[1]), yaml.safe_load(open(sys.argv[2])), Path(sys.argv[3]); B = Path(__file__).resolve().parents[2] / 'bags'
W = '0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 11_w1 11_w2 11_w3 12_w1 12_w2 12_w3'.split(); fx, fy, cx, cy = Y['K']; Kn = [[fx, 0., cx], [0., fy, cy], [0., 0., 1.]]
def T(p, q): x, y, z, w = q.x, q.y, q.z, q.w; M = np.eye(4); M[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]; M[:3, 3] = p.x, p.y, p.z; return M
def chk(j):
    n = h = 0; du = []; K = np.array(j['K'])
    for f in j['frames']:
        P = [b for b in f['dets2d'] if b.get('cls', 'pedestrian') == 'pedestrian']
        if not P: continue
        for d in f['dets3d']:
            if d.get('cls') not in ('pedestrian', 'Pedestrian', 'person'): continue
            c = np.array(f['T_cam_odom']) @ [d['x'], d['y'], d['z'], 1.]
            if not 1 < c[2] < 15: continue
            u, v, z = K @ c[:3]; u, v = u / z, v / z
            if not (0 <= u < 960 and 0 <= v < 540): continue
            n += 1; h += any(b['x1'] <= u <= b['x2'] and b['y1'] <= v <= b['y2'] for b in P); du.append(min(abs(u - (b['x1'] + b['x2']) / 2) for b in P))
    return f'{n:5d} {100*h/max(n,1):5.1f}% {np.median(du) if du else float("nan"):6.1f}px'
for w in W:
    S = {}
    with AnyReader([D / f'coda{w}'], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        for c, t, raw in r.messages([c for c in r.connections if c.topic == '/tf_static']):
            for a in r.deserialize(raw, c.msgtype).transforms: S[a.header.frame_id, a.child_frame_id] = T(a.transform.translation, a.transform.rotation)
    dc = S['front_camera_depth_optical_frame', 'front_camera_color_optical_frame']; old = S['velodyne', 'front_camera_depth_optical_frame'] @ dc; new = np.array(Y['velodyne_T_camera']).reshape(4, 4) @ dc
    for k, d in (('em', 'eagermot_out'), ('mc', 'deepfusionmot_out')):
        j = json.load(open(B / d / f'in_coda{w}.json')); a = chk(j)
        for f in j['frames']: f['T_cam_odom'] = (np.linalg.inv(new) @ old @ np.array(f['T_cam_odom'])).tolist()
        j['K'] = Kn; (O / k).mkdir(parents=True, exist_ok=True); (O / k / f'in_coda{w}.json').write_text(json.dumps(j)); print(w, k, 'old', a, '| new', chk(j), flush=True)
