#!/usr/bin/env python3
"""fig:res-failures (22/12): candidate instants of three failure cases in the final SINS paper-v2 runs on CODa (S2 rep 1).
 1 still person, never inside a camera FOV before, annotated moving earlier (stops outside), SINS track on it labelled static
 2 still bicycle inside the FOV, >= 8 m, no SINS output within 1 m and no bicycle box of the 2D detector on it
 3 SINS output PD of class bicycle > 1 m from every annotated bicycle, with annotated bicycles within 4 m
usage: failure_frames.py <window> ..."""
import json, sys
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[2]; sys.path[:0] = [str(J / 'eval')]
from harness.ros_io import load_odometry, load_obstacles, typestore; from harness.tracks import objects
import coda_eval as ce, argparse
from rosbags.highlevel import AnyReader
D = Path('/media/duccio/KINGSTON/datasets_SINS/derived'); BIKE = ('Bike', 'Scooter', 'Motorcycle'); ST = {'static', 'dynamic', 'potentially_dynamic', 'tracked'}


def run_of(w): return D / ('sins_final_v2/coda_new' if w[0] in '23' or w[:2] == '18' else 'sins_final_v2/coda') / f'{w}_r1' / f'S2_v2_coda{w if "_" in w else "0_" + w}'


def tracks(run):
    """{t_ns: [(id, x, y, l, w, yaw, state, class)]} from /sins/tracker/tracks (static tracks included), and the 2D boxes per camera."""
    T, Y = {}, {}
    with AnyReader([run], default_typestore=typestore()) as r:
        for c, _, raw in r.messages([c for c in r.connections if c.topic == '/sins/tracker/tracks' or c.topic.startswith('/yolo_seg_track')]):
            m = r.deserialize(raw, c.msgtype); t = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            if c.topic.startswith('/yolo'):
                Y.setdefault(c.topic.split('/')[2], {})[t] = [(d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y, d.results[0].hypothesis.class_id) for d in m.detections if d.results]; continue
            L = []
            for d in m.detections:
                k = [h.hypothesis.class_id for h in d.results]; q = d.bbox.center.orientation; p = d.bbox.center.position
                L.append((d.id, p.x, p.y, d.bbox.size.x, d.bbox.size.y, 2 * np.arctan2(q.z, q.w), next((x for x in k if x in ST), ''), next((x for x in k if x not in ST), '')))
            T[t] = L
    return T, Y


def main():
    for w in sys.argv[1:]:
        W = f'coda{w if "_" in w else "0_" + w}'; g = pd.read_csv(D / f'coda_windows/{W}_gt.csv', keep_default_na=False); g = g[g.track_id >= 0]; g['fov'] = g.in_fov.astype(str) == 'True'
        # motion state as scored (the CSV has none on CODa): build_gt, every state kept everywhere
        ns = argparse.Namespace(camera_only=False, dyn_speed=0.3, ignore_undefined=False, min_pts=1, min_range=1.2, pd_everywhere=True, pd_prev_observable=False, range=20.0, state_buffer=0.0)
        S = objects(ce.build_gt(str(D / f'coda_windows/{W}_gt.csv'), load_odometry(D / f'coda_windows/{W}_odom'), ns)[0]); S = dict(zip(zip(S.t_ns.astype('int64'), S.track_id.astype(int)), S.state))
        g['state'] = [S.get((int(a), int(b)), '') for a, b in zip(g.t_ns, g.track_id)]
        T, Y = tracks(run_of(w)); tt = np.array(sorted(T)); out = {1: [], 2: [], 3: []}; seen, moved = set(), set()
        for t, q in g.sort_values('t_ns').groupby('t_ns'):
            k = tt[np.argmin(abs(tt - t))]
            if abs(k - t) > 0.12e9: continue
            L = T[k]; X = np.array([(a[1], a[2]) for a in L]).reshape(-1, 2)
            for r in q.itertuples():
                if r.fov: seen.add(r.track_id)
                if r.state == 'dynamic': moved.add(r.track_id)
                if r.state != 'potentially_dynamic' or r.range > 18 or r.npts < 10: continue
                d = np.hypot(X[:, 0] - r.x, X[:, 1] - r.y) if len(X) else np.array([99.0]); c = q.loc[r.Index, 'class']; j = int(np.argmin(d))
                if c == 'Pedestrian' and r.track_id not in seen and d[j] < 0.6 and L[j][6] == 'static': out[1].append((r.track_id in moved, r.track_id, int(t), round(r.range, 1), L[j][0]))
                if c in BIKE and r.fov and r.range >= 8 and not any(d[i] < 1 and L[i][6] in ('dynamic', 'potentially_dynamic') for i in range(len(L))): out[2].append((r.track_id, int(t), round(r.range, 1), r.npts))
            b = q[q['class'].isin(BIKE)]
            for a in L:
                if a[6] == 'potentially_dynamic' and a[7] == 'bicycle' and len(b):
                    d = np.hypot(b.x - a[1], b.y - a[2]).min(); o = np.hypot(q.x - a[1], q.y - a[2]).min()
                    if 1.2 < d < 4 and o > 1.2: out[3].append((a[0], int(t), round(float(d), 2), round(a[3], 2), round(a[4], 2)))
        print('==', w)
        for n, key in ((1, lambda x: (x[0], x[1])), (2, lambda x: x[0]), (3, lambda x: x[0])):
            G = {}
            for x in out[n]: G.setdefault(key(x), []).append(x)
            print(f'  case {n}:', len(out[n]), 'rows', sorted(((len(v), k, v[len(v) // 2]) for k, v in G.items()), key=lambda z: -z[0])[:4])


if __name__ == '__main__': main()
