#!/usr/bin/env python3
"""ForeLab GT with the corrected camera (18/12/2026): recompute only the in_fov column of prepared_lever/<seq>_gt.csv with
forelab_prepare.write_gt's rule (body centre at half the helmet height, base_link z, projected with K into the colour
image, depth > 0.5 m) and T_base_cam from extrinsics_forelab.json. Robot pose from the prepared odometry (40 Hz, lever
arm applied), interpolated. Check mode --tf-static: the original T_base_cam must reproduce the stored column.
usage: regen_gt_fov.py <seq> <out csv> [--tf-static]"""
import json, sys
from pathlib import Path
import numpy as np, pandas as pd
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation as R
J = Path(__file__).resolve().parents[4]; FL = J / 'bags/forelab_loq'; P = FL / 'prepared_lever'; BASE_H = 0.373
seq, out = sys.argv[1], Path(sys.argv[2]); orig = '--tf-static' in sys.argv
E = json.load(open(J / 'eval/results/forelab/extrinsics_forelab.json'))
key = 'base_link__front_camera_color_optical_frame'
T_base_cam = np.array((E['tf_static_original'] if orig else E)[key]['matrix'])
cam = np.load(P / f'forelab_{seq}_robot_cache.npz', allow_pickle=True)['cam'].item()
K = np.array(cam['K']); Tcb = np.linalg.inv(T_base_cam)
ot, ox, oy, oyaw = [], [], [], []
with AnyReader([P / f'odom_forelab_{seq}']) as r:
    for c, t, raw in r.messages([c for c in r.connections if c.topic == '/odometry/filtered']):
        m = r.deserialize(raw, c.msgtype); q = m.pose.pose.orientation
        ot.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9); ox.append(m.pose.pose.position.x); oy.append(m.pose.pose.position.y)
        oyaw.append(R.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2])
ot = np.array(ot); o = np.argsort(ot); ot, ox, oy, oyaw = ot[o], np.array(ox)[o], np.array(oy)[o], np.unwrap(np.array(oyaw)[o])
g = pd.read_csv(P / f'forelab_{seq}_gt.csv', keep_default_na=False)
t = g.t_ns.to_numpy() / 1e9
bx, by, byaw = np.interp(t, ot, ox), np.interp(t, ot, oy), np.interp(t, ot, oyaw)
c, s = np.cos(byaw), np.sin(byaw); dx, dy = g.x.to_numpy(float) - bx, g.y.to_numpy(float) - by
pb = np.stack([c * dx + s * dy, -s * dx + c * dy, g.z.to_numpy(float) - BASE_H, np.ones(len(g))])
pc = Tcb @ pb
with np.errstate(divide='ignore', invalid='ignore'):
    u = (K[0, 0] * pc[0] + K[0, 2] * pc[2]) / pc[2]; v = (K[1, 1] * pc[1] + K[1, 2] * pc[2]) / pc[2]
fov = (pc[2] > 0.5) & (u >= 0) & (u < cam['w']) & (v >= 0) & (v < cam['h'])
old = g.in_fov.astype(str) == 'True'
print(seq, 'T_base_cam', 'tf_static' if orig else 'corrected', 'rows', len(g), 'in_fov old', round(old.mean(), 4), 'new', round(fov.mean(), 4),
      'changed rows', int((old != fov).sum()))
g['in_fov'] = fov
g.to_csv(out, index=False, float_format='%.4f')
