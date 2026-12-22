#!/usr/bin/env python3
"""ForeLab map experiment (22/12): boxes from the shared odometry frame (ForeLab: mocap) to GLIM's own odometry frame.
GLIM's BBOX rejection (glim_ros.cpp bbox_callback) maps a box to the LiDAR with T_velodyne_base * K(t)^-1, K = GLIM's own
T_world_imu, used as base_link pose. In May the shared odometry WAS GLIM's; in ForeLab it is the mocap frame, rotated by
~180 deg, so unconverted boxes remove points in the wrong places. Exact compensation, the same for every method:
  p' = W(t) p,  W(t) = T_world_imu(t) * T_mocap_base(t)^-1  with T_world_imu(t) = A * T_mocap_base(t) * T_base_imu,
so that T_velodyne_base * K(t)^-1 * p' = T_velodyne_base * T_mocap_base(t)^-1 * p. A (constant, world <- mocap) is the median
over the 'none' run of the same sequence. Box sizes, states, ages and times unchanged; velocity rotated.
usage: obstacles_to_glim_frame.py <seq> <none map bag> <obstacles bag> <out bag>"""
import shutil, sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer
from scipy.spatial.transform import Rotation as R, Slerp
J = Path(__file__).resolve().parents[4]; sys.path.insert(0, str(J / 'eval'))
from map_eval import shared_odom, base_to_imu, load_odom   # noqa: E402
from map_obstacles_from_baseline import typestore          # noqa: E402
NOVEL = '--no-velocity' in sys.argv   # twist = 0: GLIM's velocity stretch off (as for the baselines, which publish none)
seq, none, src, dst = sys.argv[1], *map(Path, sys.argv[2:5]); FL = J / 'bags/forelab_loq'; TOPIC = '/perception/tracked_dynamic_obstacles'
sh = shared_odom(seq, FL / 'prepared_calib' / f'odom_{seq}'); Tbi = base_to_imu(seq, FL / seq)
ts, i = np.unique([o[0] for o in sh], return_index=True); P = np.array([sh[k][1] for k in i]); sl = Slerp(ts, R.from_matrix(P[:, :3, :3]))


def base(t):
    t = float(np.clip(t, ts[0], ts[-1])); T = np.eye(4); T[:3, :3] = sl(t).as_matrix()
    T[:3, 3] = [np.interp(t, ts, P[:, k, 3]) for k in range(3)]
    return T


A = np.array([T @ np.linalg.inv(base(t) @ Tbi) for t, T in load_odom(none) if ts[0] <= t <= ts[-1]])
Am = np.eye(4); Am[:3, :3] = R.from_matrix(A[:, :3, :3]).mean().as_matrix()
# translation residual at the robot, not at the far origin: fit positions given the mean rotation
B = np.array([(base(t) @ Tbi)[:3, 3] for t, _ in load_odom(none) if ts[0] <= t <= ts[-1]]); G = np.array([T[:3, 3] for t, T in load_odom(none) if ts[0] <= t <= ts[-1]])
Am[:3, 3] = np.median(G - B @ Am[:3, :3].T, 0); e = np.linalg.norm(G - B @ Am[:3, :3].T - Am[:3, 3], axis=1)
ang = np.degrees((R.from_matrix(Am[:3, :3]).inv() * R.from_matrix(A[:, :3, :3])).magnitude())
print(f'{seq} A: yaw {R.from_matrix(Am[:3, :3]).as_euler("xyz", degrees=True).round(2)} t {Am[:3, 3].round(3)}; residual pos median {np.median(e):.4f} p95 {np.percentile(e, 95):.4f} m, rot p95 {np.percentile(ang, 95):.2f} deg')
if np.percentile(e, 95) > 0.10: sys.exit('GLIM does not fit the mocap odometry: STOP')
tsr = typestore(); shutil.rmtree(dst, ignore_errors=True); n = k = 0
with AnyReader([src], default_typestore=tsr) as r, Writer(dst, version=8) as w:
    cons = [c for c in r.connections if c.topic == TOPIC]; out = w.add_connection(TOPIC, 'jo_msgs/msg/ObstacleArray', typestore=tsr)
    for c, t, raw in r.messages(cons):
        m = tsr.deserialize_cdr(raw, 'jo_msgs/msg/ObstacleArray'); tb = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        Tb = base(tb); W = Am @ Tb @ Tbi @ np.linalg.inv(Tb); Rw = R.from_matrix(W[:3, :3]); n += 1
        for o in m.obstacles:
            p, q, v = o.pose.position, o.pose.orientation, o.twist.linear
            p.x, p.y, p.z = map(float, W[:3, :3] @ [p.x, p.y, p.z] + W[:3, 3])
            q.x, q.y, q.z, q.w = map(float, (Rw * R.from_quat([q.x, q.y, q.z, q.w])).as_quat()); v.x, v.y, v.z = (0.0, 0.0, 0.0) if NOVEL else map(float, Rw.apply([v.x, v.y, v.z])); k += 1
        w.write(out, t, tsr.serialize_cdr(m, 'jo_msgs/msg/ObstacleArray'))
print('wrote', dst, n, 'messages', k, 'boxes')
