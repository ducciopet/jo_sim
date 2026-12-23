#!/usr/bin/env python3
"""Do completed vehicle boxes cost pedestrians / two-wheelers? Scored matches per GT class, BASE vs RI (e4, dev x5, unseen x3). usage as vehicle_box_eval.py: <dir>"""
import sys; sys.argv = [sys.argv[0], sys.argv[1], '-']
from vehicle_box_eval import *
from harness.metrics import make_grid, sample_gt, sample_pred, _match
def f(j):
    s, d, w, k = j; js = json.load(open(f"eval/results/dev/{d}/e4/PS2/e3/PS2{'' if k == 1 else 'r' + str(k)}_{w}.json")); c = argparse.Namespace(**js['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); p0 = pd.read_pickle(f'{S}/{d}_{w}_{k}.pkl')
    raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != '']; cl = {int(a): b for a, b in zip(raw.track_id, raw['class'])}; cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False); g = make_grid(gt, cfg); R = []
    for m in ('BASE', 'RI'):
        p = make_tracks((p0 if m == 'BASE' else VB.complete(p0, od, m)[0]).assign(**{'class': ''}).to_dict('records')); q, gate, _ = C.joint_ignore(p, ign, fr, od, z, c); h = {}
        for t, G, P in zip(g, sample_gt(gt, g, cfg), sample_pred(q, g, cfg)):
            for i, *_ in _match(G, gate(t, G, P), c.match_dist)[0]: a = cl[int(G[i][0])]; h[a] = h.get(a, 0) + 1
        R += [(s, w, k, m, a, n) for a, n in h.items()]
    return R
if __name__ == '__main__':
    with Pool(12) as P: A = pd.DataFrame(sum(P.map(f, JOBS, chunksize=1), []), columns='set w k mode cls hit'.split())
    A['cls'] = A.cls.where(A.cls.isin(SMALL), 'vehicle/other'); B = A.groupby(['set', 'cls', 'mode']).hit.sum().unstack(fill_value=0); B = B.div([{'dev': 5, 'new': 3}[i[0]] for i in B.index], axis=0); B['diff'] = B.RI - B.BASE; print('matched scored frames per rep\n', B.round(1).to_string())
