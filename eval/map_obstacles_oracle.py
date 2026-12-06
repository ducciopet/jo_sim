#!/usr/bin/env python3
"""
Map experiment ORACLE obstacle stream (paper A8 extras, 06/12): the mocap person (GT tracks of the lab benchmark, mocap frame and
clock) rewritten as the jo_msgs/ObstacleArray stream GLIM's BBOX rejection reads (/perception/tracked_dynamic_obstacles), in the
odom frame and robot clock: xy through inverse(T_mocap_odom), t - delta (own_r9a alignment_v2.json, as map_eval.py). One message
per GT frame, every person a STATUS_DYNAMIC box of --size x --size, from the floor (odom z --floor) to --height above it.
An UPPER BOUND, not a method: it knows where the person is. --size 1.6 = map_eval's 0.8 m person radius (the base_link ->
robot-marker offset is unobservable, so the person's points sit up to ~0.6 m from the mocap position).

usage: map_obstacles_oracle.py <seq e.g. 20260519_1950> [--size 1.6] [--height 2.2] [--floor -0.3]
writes bags/replay/obs_oracle_<seq> (rosbag2, sqlite3)
"""

import argparse
import json
import shutil
import sys
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Writer

sys.path.insert(0, str(Path(__file__).resolve().parent))
from harness.gt_mocap import compose, inverse  # noqa: E402
from harness.tracks import read_tracks  # noqa: E402
from map_obstacles_from_baseline import typestore  # noqa: E402

REPO = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('seq')
    ap.add_argument('--size', type=float, default=1.6)
    ap.add_argument('--height', type=float, default=2.2)
    ap.add_argument('--floor', type=float, default=-0.3)
    a = ap.parse_args()
    res = REPO / 'eval' / 'results' / 'own_r9a'
    al = json.loads((res / 'alignment_v2.json').read_text())
    T_om = inverse(np.array(al['T_mocap_odom'][a.seq]))
    dns = int(round(al['delta'][a.seq] * 1e9))
    gt = read_tracks(res / a.seq / 'gt' / 'tracks.csv')
    out = REPO / 'bags' / 'replay' / f'obs_oracle_{a.seq}'
    shutil.rmtree(out, ignore_errors=True)
    ts = typestore()
    T = ts.types
    Obstacle, ObstacleArray = T['jo_msgs/msg/Obstacle'], T['jo_msgs/msg/ObstacleArray']
    Header, Time = T['std_msgs/msg/Header'], T['builtin_interfaces/msg/Time']
    Pose, Point, Quat = T['geometry_msgs/msg/Pose'], T['geometry_msgs/msg/Point'], T['geometry_msgs/msg/Quaternion']
    Vec3, Twist, Accel = T['geometry_msgs/msg/Vector3'], T['geometry_msgs/msg/Twist'], T['geometry_msgs/msg/Accel']
    zero = lambda: Vec3(x=0.0, y=0.0, z=0.0)
    n = 0
    with Writer(out, version=8) as w:
        conn = w.add_connection('/perception/tracked_dynamic_obstacles', 'jo_msgs/msg/ObstacleArray', typestore=ts)
        for t_ns, g in gt.groupby('t_ns'):
            t_r = int(t_ns) - dns
            stamp = Time(sec=t_r // 1_000_000_000, nanosec=t_r % 1_000_000_000)
            obs = []
            for _, b in g[g['track_id'] >= 0].iterrows():
                if not np.isfinite(b['x']):
                    continue
                x, y, _ = compose(T_om, np.array([b['x'], b['y'], 0.0]))
                obs.append(Obstacle(
                    header=Header(stamp=stamp, frame_id='odom'), track_id=int(b['track_id']), track_age=1000,
                    status=Obstacle.STATUS_DYNAMIC,
                    pose=Pose(position=Point(x=float(x), y=float(y), z=float(a.floor + a.height / 2)),
                              orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0)),
                    size=Vec3(x=a.size, y=a.size, z=a.height),
                    twist=Twist(linear=zero(), angular=zero()), accel=Accel(linear=zero(), angular=zero())))
                n += 1
            w.write(conn, t_r, ts.serialize_cdr(ObstacleArray(header=Header(stamp=stamp, frame_id='odom'), obstacles=obs),
                                                 'jo_msgs/msg/ObstacleArray'))
    print('wrote', out, n, 'person boxes')


if __name__ == '__main__':
    main()
