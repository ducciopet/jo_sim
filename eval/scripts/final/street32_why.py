#!/usr/bin/env python3
"""Why street_v20ti finds fewer moving agents than street_v19pb (29/12). (1) The same scores with the reference labelled with its own instant (stamp - 43 ms). (2) Reference rows within 15 m, moving > 0.5 m/s: is there a
published moving box within 1 m, a published still one, a track that is not published (its state), or nothing; and agent by agent, seconds from its first row to its first moving box.
usage (evaluation container): street32_why.py"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
import numpy as np, pandas as pd, rosbag2_py as r
from rclpy.serialization import deserialize_message as de
from vision_msgs.msg import Detection3DArray
sys.path[:0] = ['eval']
from harness.ros_io import load_obstacles, load_odometry
P = [x for x in os.environ.get('ARMS', 'street_v19pb street_v20ti').split()]; run = lambda p: f'bags/final_scratch/mdp_runs/{p}_' + os.environ.get('SUF', 'r1')
def sc(a):
    p, n = a; g = pd.read_csv(f'bags/mdp/mdp_street{n}_gt.csv'); g['t_ns'] -= 43_000_000; f = f'/tmp/{p}{n}.csv'; g.to_csv(f, index=False); o = f'/tmp/{p}{n}.json'
    q = subprocess.run(['python3', 'eval/coda_eval.py', '--run', run(p), '--gt', f, '--odom', 'bags/mdp/mdp_street_odom', '--range', '15', '--out', o], capture_output=True, text=True); assert q.returncode == 0, q.stderr[-400:]; return json.load(open(o))['metrics']['dynamic_only']
J = [] if '--states' in sys.argv else [(p, n) for n in ('', '_vehicle', '_person') for p in P]
with ThreadPoolExecutor(6) as X:
    for (p, n), d in zip(J, X.map(sc, J)): print(f"reference at its own instant {n or 'all':9s} {p} errors {d['fp']+d['fn']+d['idsw']} recall {100*d['tp']/d['num_gt']:.1f} precision {100*d['tp']/(d['tp']+d['fp']):.1f} motp {d['motp']:.3f}")
g = pd.read_csv('bags/mdp/mdp_street_gt.csv'); g = g[g.track_id != -1]; od = load_odometry('bags/mdp/mdp_street_odom'); od = np.asarray(od, float); ox, oy = np.median(od[:, 1]), np.median(od[:, 2])
L = []
for i, x in g.groupby('track_id'):
    x = x.sort_values('t_ns')
    if len(x) < 6: continue
    t = x.t_ns.values / 1e9; x = x.assign(sp=np.hypot(np.gradient(x.x.rolling(5, 1, True).mean(), t), np.gradient(x.y.rolling(5, 1, True).mean(), t)), rng=np.hypot(x.x - ox, x.y - oy)); L.append(x)
G = pd.concat(L); G = G[(G.rng < 15) & (G.sp > .5)]
for p in P:
    ob = load_obstacles(run(p))[0]; ob = ob[ob.l.notna()]; B = {k: (v.x.values, v.y.values, v.state.values, v.track_id.values) for k, v in ob.groupby('t_ns')}; K = np.array(sorted(B)); T = {}
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=run(p), storage_id=''), r.ConverterOptions('', '')); R.set_filter(r.StorageFilter(topics=['/sins/tracker/tracks', '/sins/dbscan_detector/fused/detections3d'])); F = {}
    while R.has_next():
        k, m, _ = R.read_next(); m = de(m, Detection3DArray); (T if k.endswith('tracks') else F)[m.header.stamp.sec * 10**9 + m.header.stamp.nanosec] = np.array([(d.bbox.center.position.x, d.bbox.center.position.y) for d in m.detections]).reshape(-1, 2)
    KT, KF = np.array(sorted(T)), np.array(sorted(F)); near = lambda KK, D, t, x, y: (lambda a: len(a) and np.hypot(a[:, 0] - x, a[:, 1] - y).min() < 1.)(D[KK[np.argmin(abs(KK - t))]])
    c = []
    for q in G.itertuples():
        k = K[np.argmin(abs(K - q.t_ns))]; b = B[k]; s = 'nothing'
        if abs(k - q.t_ns) < 12e7:
            d = np.hypot(b[0] - q.x, b[1] - q.y); n = d < 1.
            if n.any(): s = 'moving box' if (b[2][n] == 'dynamic').any() else 'still box published'
        if s == 'nothing': s = 'track not published' if near(KT, T, q.t_ns, q.x, q.y) else 'cluster without a track' if near(KF, F, q.t_ns, q.x, q.y) else 'no cluster'
        c.append(s)
    G[p] = c; print(p, {k: int(v) for k, v in pd.Series(c).value_counts().items()})
print(pd.crosstab(G[P[0]], G[P[1]]).to_string()); lat = {p: G.groupby('track_id').apply(lambda x: (x.t_ns[x[p] == 'moving box'].min() - x.t_ns.min()) / 1e9, include_groups=False) for p in P}; a = pd.DataFrame(lat); print('agents', len(a), 'found', a.notna().sum().to_dict(), '| both found: seconds to the first moving box, median', a.dropna().median().round(2).to_dict(), 'mean', a.dropna().mean().round(2).to_dict(), '| later in B', int((a.dropna()[P[1]] > a.dropna()[P[0]] + .05).sum()), 'earlier', int((a.dropna()[P[1]] < a.dropna()[P[0]] - .05).sum()))
