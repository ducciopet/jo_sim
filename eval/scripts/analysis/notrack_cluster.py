#!/usr/bin/env python3
"""Why the agents of cause '5 not clustered' (notrack_stage.py) have no LiDAR box (29/12). The node's DBSCAN is redone on the recorded /sins/lidar/processed (same adaptive radius, 8 points, without its tall/low split):
  noise          most of the agent's points belong to no cluster (too sparse for 8 points within the radius)
  too large      most of them are in a cluster dropped by max_box_extent / max_box_volume
  too small      in a cluster below min_box_volume
  box elsewhere  in a valid cluster whose box does not hold the agent's centre (within 0.5 m of it or box + 0.3 m)
  box on it      a valid box holds it: this copy and the node disagree (split, or another scan)
usage (evaluation container): notrack_cluster.py <stage csv.gz> <replay dir> <windows dir> <out csv.gz>"""
import sys; ARGS = F, RD, D, OUT = sys.argv[1:5]; sys.argv = ['x', F, RD, D, '/dev/null']
from notrack_stage import *; F, RD, D, OUT = ARGS
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
def dbscan(P, o):
    r = np.linalg.norm(P - o, axis=1); e = .18 + (.45 - .18) * np.clip(r / 15., 0, 1); ez = np.maximum(e, 1.4 * r * np.tan(np.radians(.33))); T = cKDTree(P[:, :2]); q = T.query_pairs(.45, output_type='ndarray'); i, j = q[:, 0], q[:, 1]; d = np.hypot(*(P[i, :2] - P[j, :2]).T); dz = np.abs(P[i, 2] - P[j, 2])
    m = np.minimum(e[i], e[j]); mz = np.minimum(ez[i], ez[j]); k = (d / m) ** 2 + (dz / mz) ** 2 <= 1; i, j = i[k], j[k]; n = np.bincount(np.r_[i, j], minlength=len(P)) + 1; core = n >= 8; c = core[i] & core[j]
    L = connected_components(coo_matrix((np.ones(c.sum()), (i[c], j[c])), shape=(len(P),) * 2), directed=False)[1]; lab = np.where(core, L, -1)
    for a, b in ((i, j), (j, i)): h = core[a] & ~core[b]; lab[b[h]] = lab[a[h]]
    return lab, n
def one(w):
    A = pd.read_csv(F, keep_default_na=False); A = A[(A.w == w) & (A.cause == '5 not clustered')]; g = pd.read_csv(f'{D}/coda{w}_gt.csv', keep_default_na=False); g = g[g['class'] != '']; num = 'x y z l w h yaw'.split(); g[num] = g[num].astype(float); K = {(int(q.t_ns), int(q.track_id)): q for q in g.itertuples()}; od = {}; cl = {}; R = []
    for k, m in reader(f'{RD}/{w}/bag', ['/sins/lidar/processed', '/odometry/filtered']):
        if k[1] == 'o': od[stamp_ns(m.header)] = np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])
        else: cl[stamp_ns(m.header)] = pc.read_points_numpy(m, field_names=('x', 'y', 'z')).astype(float)
    ts, ot, memo = np.array(sorted(cl)), np.array(sorted(od)), {}
    for r in A.itertuples():
        a = K[int(r.t_ns), int(r.id)]; s = int(ts[np.argmin(np.abs(ts - int(r.t_ns)))])
        if s not in memo: P = cl[s]; memo = {s: (P, *dbscan(P, od[int(ot[np.argmin(np.abs(ot - s))])]))}
        P, lab, n = memo[s]; I = inside(P, a); u, c = np.unique(lab[I], return_counts=True); b = u[np.argmax(c)]; ext = (0, 0, 0); npt = 0; share = 0.; full = False
        if b < 0: why = 'noise'; full = bool((n[I] >= 5).any())
        else:
            Q = P[lab == b]; npt = len(Q); C, V = np.linalg.eigh(np.cov(Q[:, :2].T))[1].T, None; q = (Q[:, :2]) @ C.T; lo, hi = q.min(0), q.max(0); e2 = np.sort(hi - lo)[::-1]; h = np.ptp(Q[:, 2]); ext = (*e2, h); share = I.sum() / npt; vol = e2[0] * e2[1] * h; ac = np.array([a.x, a.y]) @ C.T
            why = 'too large' if e2[0] > 12 or e2[1] > 6 or h > 4 or vol > 120 else 'too small' if vol < .02 else 'box on it' if ((ac >= lo - .3) & (ac <= hi + .3)).all() or np.hypot(*(ac - (lo + hi) / 2)) <= .5 else 'box elsewhere'
        R.append(dict(w=w, id=r.id, t=r.t, grp=r.grp, state=r.state, rng=r.rng, pts=int(I.sum()), why=why, near5=full, L=ext[0], W=ext[1], H=ext[2], cluster=npt, share=share, yolo=r.yolo, best=int(n[I].max())))
    return R
if __name__ == '__main__':
    pd.set_option('display.width', 220); W = sorted(p.parent.name for p in Path(RD).glob('*/bag'))
    with Pool(5) as P: A = pd.DataFrame(sum(P.map(one, W, chunksize=1), []))
    A.to_csv(OUT, index=False); print(A.groupby(['why', 'grp', 'state']).size().unstack([1, 2], fill_value=0).assign(all=lambda x: x.sum(axis=1)).to_string()); print(A.groupby(['why', 'w']).size().unstack(fill_value=0).to_string()); print(A.groupby('why')[['rng', 'pts', 'best', 'L', 'W', 'H', 'cluster', 'share']].median().round(2).to_string()); print('YOLO sees it:', A.groupby('why').yolo.mean().round(2).to_dict()); print(A.groupby(['why', 'w', 'id', 'grp', 'state']).size().sort_values(ascending=False).head(16).to_string())
