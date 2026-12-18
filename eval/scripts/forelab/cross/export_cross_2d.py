#!/usr/bin/env python3
"""
Cross-domain inputs for the camera-LiDAR trackers (EagerMOT multi-class = run_eagermot_coda_mc.py, DeepFusionMOT = run_deepfusionmot_coda.py, both UNCHANGED): same json as the CODa exporters
(deepfusionmot/export_inputs_coda_new.py).
  3D  CODa-trained CenterPoint detections of this PC's ST run on the item (crossdomain/ST/<ds>/raw/<item>_dets.csv, odom frame), car / pedestrian / cyclist, score > 0.3 (as on CODa)
  2D  lab : /yolo_seg_track/front_camera/detections of the SINS final run, rep 1 (SF), nearest in time (<= 0.1 s), as on CODa; person -> pedestrian, car/truck/bus -> car, bicycle/motorcycle -> cyclist
      kitti: <2d dir>/<item>.csv (t_ns,x1,y1,x2,y2,class,score) produced with SINS's YOLO setup, same time rule and class map
  camera  lab : K and image size from camera_info (plumb_bob distortion ignored, as in the earlier lab adapter export_inputs.py), T_cam_odom = (T_odom_base(t) T_base_cam)^-1, base_link ->
                front_camera_color_optical_frame from the bag's /tf_static, odometry message nearest in time
          kitti: K, image size and per-frame T_cam_odom of final_inputs/kitti/<item>_cam.json (the cam2 data SINS's inputs were built with)
One frame per LiDAR scan (all scans of the ST run, with or without detections).
ForeLab copy (18/12/2026): ds "forelab", item moving|steady = the lab rule with the ForeLab bag, odometry, SINS S2 run and local ST outputs.
usage: export_cross_2d.py <lab|kitti|forelab> <item> <out json> [<2d csv dir, kitti>]
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from rosbags.highlevel import AnyReader

REPO = Path(__file__).resolve().parents[4]   # ForeLab copy lives one level deeper (eval/scripts/forelab/cross)
sys.path.insert(0, str(REPO / 'eval'))
from harness.ros_io import typestore  # noqa: E402

N = Path('/mnt/konstanz/datasets_SINS/derived')
CLASS_2D = {'person': 'pedestrian', 'pedestrian': 'pedestrian', 'car': 'car', 'truck': 'car', 'bus': 'car', 'bicycle': 'cyclist', 'motorcycle': 'cyclist', 'cyclist': 'cyclist'}
CAM_FRAME = 'front_camera_color_optical_frame'


def T_of(p, q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = (x * x + y * y + z * z + w * w) ** 0.5
    x, y, z, w = x / n, y / n, z / n, w / n
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def stamp(h):
    return h.stamp.sec * 10**9 + h.stamp.nanosec


def lab(item, sensor=None, run=None, odom=None):
    sensor = sensor or N / 'lab_qualisys/bags_benchmark' / f'duccio_test_{item}_0'
    run = run or N / 'sins_final/lab' / f'{item}_r1' / f'SF_{item}'
    odom = odom or N / 'lab_qualisys/replay' / f'odom_{item}'
    K, size, tfs = None, None, {}
    with AnyReader([sensor], default_typestore=typestore()) as r:
        for c, t, raw in r.messages([c for c in r.connections if c.topic == '/tf_static']):
            for tr in r.deserialize(raw, c.msgtype).transforms:
                tfs[tr.child_frame_id] = (tr.header.frame_id, T_of(tr.transform.translation, tr.transform.rotation))
        for c, t, raw in r.messages([c for c in r.connections if c.topic == '/front_camera/camera/color/camera_info']):
            m = r.deserialize(raw, c.msgtype)
            assert m.header.frame_id == CAM_FRAME, m.header.frame_id
            K, size, dist = np.array(m.k).reshape(3, 3).tolist(), (int(m.height), int(m.width)), [float(v) for v in m.d]
            break
    T_base_cam, f = np.eye(4), CAM_FRAME
    while f != 'base_link':
        parent, Tp = tfs[f]
        T_base_cam, f = Tp @ T_base_cam, parent
    dets2d = []
    with AnyReader([run], default_typestore=typestore()) as r:
        conns = [c for c in r.connections if c.topic == '/yolo_seg_track/front_camera/detections']
        assert conns, 'no YOLO detections in ' + str(run)
        for c, t, raw in r.messages(conns):
            m = r.deserialize(raw, c.msgtype)
            boxes = []
            for d in m.detections:
                cls = CLASS_2D.get(d.results[0].hypothesis.class_id) if d.results else None
                if cls is None:
                    continue
                cx, cy, sx, sy = d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y
                boxes.append(dict(x1=cx - sx / 2, y1=cy - sy / 2, x2=cx + sx / 2, y2=cy + sy / 2, score=float(d.results[0].hypothesis.score), cls=cls))
            dets2d.append((stamp(m.header), boxes))
    odo = []
    with AnyReader([odom], default_typestore=typestore()) as r:
        for c, t, raw in r.messages([c for c in r.connections if c.topic == '/odometry/filtered']):
            m = r.deserialize(raw, c.msgtype)
            odo.append((stamp(m.header), T_of(m.pose.pose.position, m.pose.pose.orientation)))
    odo.sort(key=lambda o: o[0])
    to = np.array([o[0] for o in odo], np.int64)

    def cam_of(t_ns):
        j = int(np.argmin(np.abs(to - t_ns)))
        return np.linalg.inv(odo[j][1] @ T_base_cam)

    return K, size, cam_of, dets2d, dict(sins_run=str(run), distortion_ignored=dist, T_base_cam=T_base_cam.tolist())


def kitti(item, d2dir):
    cam = json.load(open(N / 'final_inputs/kitti' / f'{item}_cam.json'))
    tc = np.array([int(round(f['t'] * 1e9)) for f in cam['frames']], np.int64)

    def cam_of(t_ns):
        j = int(np.argmin(np.abs(tc - t_ns)))
        assert abs(int(tc[j]) - t_ns) < 1_000_000, ('no camera pose for scan', t_ns)
        return np.array(cam['frames'][j]['T_cam_odom'])

    d = pd.read_csv(Path(d2dir) / f'{item}.csv')
    dets2d = []
    for t, g in d.groupby('t_ns'):
        boxes = [dict(x1=float(r.x1), y1=float(r.y1), x2=float(r.x2), y2=float(r.y2), score=float(r.score), cls=CLASS_2D[r['class']])
                 for _, r in g.iterrows() if r['class'] in CLASS_2D]
        dets2d.append((int(t), boxes))
    return cam['K'], tuple(cam['img_shape']), cam_of, dets2d, dict(det2d_csv=str(Path(d2dir) / f'{item}.csv'))


def main():
    ds, item, out = sys.argv[1], sys.argv[2], Path(sys.argv[3])
    raw = N / 'baselines_ext/crossdomain/ST' / ds / 'raw'
    if ds == 'forelab':   # ForeLab (18/12/2026): the lab rule with the ForeLab inputs: SINS run rep 1 = S2, LOQ local ST outputs
        FL = REPO / 'bags/forelab_loq'
        raw = FL / 'cross/out'
    scans = np.sort(pd.read_csv(raw / f'{item}_tracks.csv', usecols=['t_ns'])['t_ns'].unique()).astype(np.int64)
    d3 = pd.read_csv(raw / f'{item}_dets.csv')
    d3 = d3[(d3.id == -1) & d3.label.isin(['car', 'pedestrian', 'cyclist']) & (d3.score > 0.3)]
    by_t = {int(t): g for t, g in d3.groupby('t_ns')}
    if ds == 'forelab':
        K, size, cam_of, dets2d, info = lab(item, FL / f'forelab_{item}', FL / f'runs/S2_forelab_{item}', FL / f'odom_forelab_{item}')
    else:
        K, size, cam_of, dets2d, info = lab(item) if ds == 'lab' else kitti(item, sys.argv[4])
    dets2d.sort(key=lambda d: d[0])
    t2d = np.array([d[0] for d in dets2d], np.int64)
    frames = []
    for t_ns in scans:
        t_ns = int(t_ns)
        g = by_t.get(t_ns)
        dets3d = [] if g is None else [dict(x=r.x, y=r.y, z=r.z, l=r.l, w=r.w, h=r.h, yaw=r.yaw, score=r.score, cls=r.label) for r in g.itertuples()]
        boxes2d = []
        if len(t2d):
            i = int(np.argmin(np.abs(t2d - t_ns)))
            if abs(int(t2d[i]) - t_ns) <= 100_000_000:
                boxes2d = dets2d[i][1]
        frames.append(dict(t=t_ns * 1e-9, t_ns=t_ns, dets3d=dets3d, dets2d=boxes2d, T_cam_odom=cam_of(t_ns).tolist()))
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(dict(seq=f'{ds}{item}', rep='a', K=K, img_shape=size, frames=frames, source=info)))
    n3 = pd.Series([d['cls'] for f in frames for d in f['dets3d']]).value_counts().to_dict()
    n2 = pd.Series([d['cls'] for f in frames for d in f['dets2d']]).value_counts().to_dict()
    print(f'wrote {out}: {len(frames)} frames; 3D {n3}; 2D {n2}; frames with 2D boxes {sum(1 for f in frames if f["dets2d"])}')


if __name__ == '__main__':
    main()
