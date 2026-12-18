#!/usr/bin/env python3
"""
Cross-domain inputs for the UNCHANGED infer_coda.py (CODa-trained CenterPoint + SimpleTrack): from a final-input ROS2 bag (KITTI / JRDB / DOALS / lab) one .bin per scan (float32 x y z i) and the
manifest .npz (t_ns, ego2global, lidar) infer_coda.py reads. Declared adaptations (agreed with the coordinator before any run, same rule on every set, nothing tuned):
  - intensity channel = 0 (CODa 3d_comp, the model's source data, has intensity exactly 0)
  - sensor-height compensation: z_in = z + dz, dz = h_target - 0.815 m. h_target = height of the LiDAR above base_footprint from the bag's /tf_static; 0.815 m = median lidar_height_m of the 9 CODa
    windows 2/3/18 (derived/coda_windows/<w>_gt.json). The shift is removed from the output through ego2global = T_odom_velodyne @ Tz(-dz), so tracks and detections come out in the unshifted odom frame.
  - non-finite points and exact (0,0,0) no-return points removed (before the shift)
  - one sweep per scan, as on CODa; ego2global = odometry (/odometry/filtered, base_link in odom) at the scan stamp (linear / slerp interpolation) composed with base_link -> velodyne
t_ns = header stamp of the scan. Nothing here reads ground truth.
usage: make_manifest_cross.py <sensor bag dir> <odom bag dir> <out dir> <name>
"""
import json
import sys
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
from scipy.spatial.transform import Rotation, Slerp

H_CODA = 0.815
TS = get_typestore(Stores.ROS2_JAZZY)
DT = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def tmat(p, q):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def read(bag, topics):
    with Reader(Path(bag)) as r:
        con = [c for c in r.connections if c.topic in topics]
        for c, t, raw in r.messages(connections=con):
            yield c.topic, TS.deserialize_cdr(raw, c.msgtype)


def main():
    sensor, odom, out, name = sys.argv[1], sys.argv[2], Path(sys.argv[3]).resolve(), sys.argv[4]
    (out / name).mkdir(parents=True, exist_ok=True)

    ot, op, oq = [], [], []
    for _, m in read(odom, ['/odometry/filtered']):
        assert m.header.frame_id.lstrip('/') == 'odom' and m.child_frame_id.lstrip('/') == 'base_link', (m.header.frame_id, m.child_frame_id)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        ot.append(ns(m.header.stamp)); op.append([p.x, p.y, p.z]); oq.append([q.x, q.y, q.z, q.w])
    order = np.argsort(ot, kind='stable')
    ot, op, oq = np.array(ot, np.int64)[order], np.array(op)[order], np.array(oq)[order]
    keep = np.concatenate([[True], np.diff(ot) > 0])
    ot, op, oq = ot[keep], op[keep], oq[keep]
    rel = (ot - ot[0]).astype(np.float64)
    slerp = Slerp(rel, Rotation.from_quat(oq))

    tf = {}
    for _, m in read(sensor, ['/tf_static']):
        for tr in m.transforms:
            tf[(tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/'))] = tmat(tr.transform.translation, tr.transform.rotation)
    T_base_velo = tf[('base_link', 'velodyne')]
    T_base_foot = tf[('base_link', 'base_footprint')]
    h_target = float(T_base_velo[2, 3] - T_base_foot[2, 3])
    dz = h_target - H_CODA
    Tz = np.eye(4); Tz[2, 3] = -dz

    t_list, e_list, f_list, n_in, n_out, gap = [], [], [], [], [], []
    imax = 0.0
    clamped = 0
    frames = set()
    for k, (_, m) in enumerate(read(sensor, ['/velodyne_points'])):
        assert not m.is_bigendian
        frames.add(m.header.frame_id.lstrip('/'))
        off = {f.name: (f.offset, DT[f.datatype]) for f in m.fields}
        buf = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)

        def col(c):
            o, d = off[c]
            return buf[:, o:o + np.dtype(d).itemsize].copy().view(d)[:, 0]

        xyz = np.stack([col('x'), col('y'), col('z')], axis=1).astype(np.float32)
        ok = np.isfinite(xyz).all(axis=1) & (np.abs(xyz).sum(axis=1) > 0)
        if 'intensity' in off and k % 100 == 0:
            i = col('intensity'); i = i[np.isfinite(i)]
            imax = max(imax, float(i.max()) if len(i) else 0.0)
        arr = np.zeros((int(ok.sum()), 4), np.float32)
        arr[:, :3] = xyz[ok]
        arr[:, 2] += np.float32(dz)
        f = out / name / f'{k:06d}.bin'
        arr.tofile(f)
        t = ns(m.header.stamp)
        r = float(t - ot[0])
        rc = float(np.clip(r, rel[0], rel[-1]))
        clamped += int(abs(rc - r) > 1e6)
        T = np.eye(4)
        T[:3, :3] = slerp([rc])[0].as_matrix()
        T[:3, 3] = [np.interp(rc, rel, op[:, d]) for d in range(3)]
        gap.append(float(np.min(np.abs(rel - r))) * 1e-9)
        t_list.append(t); e_list.append(T @ T_base_velo @ Tz); f_list.append(str(f))
        n_in.append(len(xyz)); n_out.append(len(arr))
    assert frames == {'velodyne'}, frames
    assert np.all(np.diff(t_list) > 0), 'scan stamps not strictly increasing'
    np.savez(out / f'{name}.npz', t_ns=np.array(t_list, np.int64), ego2global=np.array(e_list), lidar=np.array(f_list))
    info = dict(name=name, sensor_bag=str(sensor), odom_bag=str(odom), scans=len(t_list), h_target_m=round(h_target, 4), h_coda_m=H_CODA, dz_m=round(dz, 4),
                T_base_velodyne=T_base_velo.tolist(), intensity='set to 0', intensity_max_in_source_sampled=imax, points_per_scan_in_median=int(np.median(n_in)),
                points_per_scan_kept_median=int(np.median(n_out)), odom_messages=len(ot), scans_outside_odom_range_by_over_1ms=clamped,
                odom_nearest_stamp_gap_s_max=round(max(gap), 4))
    json.dump(info, open(out / f'{name}_input.json', 'w'), indent=1)
    print(json.dumps({k: v for k, v in info.items() if k != 'T_base_velodyne'}))


if __name__ == '__main__':
    main()
