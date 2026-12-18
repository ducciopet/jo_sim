#!/usr/bin/env python3
"""ForeLab corrected extrinsics (18/12/2026) from calib_18dec.md: one file every adapter reads.
  base_link -> velodyne: tf_static x, y and yaw kept; z = 1.079 (velodyne above the floor, LiDAR floor plane) - 0.373
    (base_link above the floor, tf_static base_footprint); roll/pitch so that the LiDAR floor normal is base +z.
  base_link -> front_camera_link: such that front_camera_depth_optical_frame = T_base_velodyne(new) @ T_velodyne_depthopt
    (corrected, floor + planar ICP); the camera-internal frames (link -> depth/color optical) are kept from tf_static.
-> eval/results/forelab/extrinsics_forelab.json (4x4 matrices + xyz/quaternion; also the tf_static originals)"""
import json, sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation as R
J = Path(__file__).resolve().parents[4]; FL = J / 'bags/forelab_loq'
def T(p, q): M = np.eye(4); M[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); M[:3, 3] = [p.x, p.y, p.z]; return M
tfs = {}
with AnyReader([FL / 'forelab_steady']) as r:
    for c, t, raw in r.messages([c for c in r.connections if c.topic == '/tf_static']):
        for tr in r.deserialize(raw, c.msgtype).transforms: tfs[tr.child_frame_id] = (tr.header.frame_id, T(tr.transform.translation, tr.transform.rotation))
def chain(f, root='base_link'):
    M = np.eye(4)
    while f != root: p, Tp = tfs[f]; M, f = Tp @ M, p
    return M
assert tfs['velodyne'][0] == 'base_link' and tfs['front_camera_link'][0] == 'base_link', (tfs['velodyne'][0], tfs['front_camera_link'][0])
nl = np.array([0.0196, 0.0051, 0.9998]); nl /= np.linalg.norm(nl)          # calib_18dec.md, LiDAR floor normal
v = np.cross(nl, [0, 0, 1]); s = np.linalg.norm(v); c = nl[2]; Vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
Rlev = np.eye(3) + Vx + Vx @ Vx * ((1 - c) / s ** 2)
Tbv_tf = tfs['velodyne'][1]; Tbv = np.eye(4); Tbv[:3, :3] = Rlev @ Tbv_tf[:3, :3]; Tbv[:3, 3] = [Tbv_tf[0, 3], Tbv_tf[1, 3], 1.079 - 0.373]
Tvd = np.load(J / 'eval/results/forelab/T_velodyne_depthopt_corrected_steady.npy')
T_link_d = np.linalg.inv(tfs['front_camera_link'][1]) @ chain('front_camera_depth_optical_frame')
Tbl = Tbv @ Tvd @ np.linalg.inv(T_link_d)
Tbc = Tbl @ np.linalg.inv(tfs['front_camera_link'][1]) @ chain('front_camera_color_optical_frame')
def pack(M): return dict(matrix=M.tolist(), xyz=M[:3, 3].tolist(), quat_xyzw=R.from_matrix(M[:3, :3]).as_quat().tolist(), rpy_deg=R.from_matrix(M[:3, :3]).as_euler('xyz', degrees=True).tolist())
out = dict(source='calib_18dec.md; make_extrinsics.py', base_link__velodyne=pack(Tbv), base_link__front_camera_link=pack(Tbl),
           base_link__front_camera_color_optical_frame=pack(Tbc), base_link__front_camera_depth_optical_frame=pack(Tbl @ T_link_d),
           tf_static_original=dict(base_link__velodyne=pack(Tbv_tf), base_link__front_camera_link=pack(tfs['front_camera_link'][1]),
                                   base_link__front_camera_color_optical_frame=pack(chain('front_camera_color_optical_frame'))))
json.dump(out, open(J / 'eval/results/forelab/extrinsics_forelab.json', 'w'), indent=1)
for k in ('base_link__velodyne', 'base_link__front_camera_link', 'base_link__front_camera_color_optical_frame'):
    print(k, 'xyz', np.round(out[k]['xyz'], 4), 'rpy', np.round(out[k]['rpy_deg'], 2), '| tf_static', np.round(out['tf_static_original'][k]['xyz'], 4), np.round(out['tf_static_original'][k]['rpy_deg'], 2))
