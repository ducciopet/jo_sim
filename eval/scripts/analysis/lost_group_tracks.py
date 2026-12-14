#!/usr/bin/env python3
"""V7e follow-up (user 14/12): on CODa 16_w1, follow the person tracks that end while the person is still there (the 'displaced'
rows: a neighbour's track 1-2.5 m away). For every episode = a GT person that was matched to its own published track T and becomes
unmatched OUT of the camera FOV, at the first unmatched tick:
  stolen     T is published and matched to ANOTHER GT agent (identity jumped to the neighbour)
  pub_far    T is published, unmatched, > 1 m from the person
  unpub      T is still on /sins/tracker/tracks but not published (state shown)
  gone       T no longer on /sins/tracker/tracks (deleted); last tracker log lines naming #T within 1 s are collected
e3 view and matching as displaced_diag.py; B0 vs SLG, reps 1-3. -> eval/results/dev/scanleaf/lost_group_tracks.{json,md}"""
import argparse, json, re, sys
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np, pandas as pd
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'eval')); sys.path.insert(0, str(REPO / 'eval/scripts/analysis'))
import displaced_diag as D   # noqa
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match   # noqa
from harness.ros_io import load_obstacles, load_odometry, typestore   # noqa
from rosbags.highlevel import AnyReader   # noqa
W_ = '16_w1'


def tracks(bag):
    T, B = [], []
    with AnyReader([Path(bag)], default_typestore=typestore()) as r:
        for c, _, raw in r.messages([c for c in r.connections if c.topic == '/sins/tracker/tracks']):
            m = r.deserialize(raw, c.msgtype)
            B.append({re.sub(r'\D', '', d.id) and int(re.sub(r'\D', '', d.id)): (d.bbox.center.position.x, d.bbox.center.position.y,
                      d.results[0].hypothesis.class_id if d.results else '') for d in m.detections})
            T.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    o = np.argsort(T); return np.array(T)[o], [B[i] for i in o]


def one(job):
    arm, k = job; c = W_; t = arm if k == 1 else f'{arm}r{k}'
    run = D.RUN / arm / f'{W_}_r{k}' / f'{t}_v2_coda{c}'; logd = Path(str(run) + '_logs')
    a = argparse.Namespace(**D.BASE); a.gt = str(D.W / f'coda{c}_gt.csv'); a.odom = str(D.W / f'coda{c}_odom'); a.run = str(run)
    a.coda_root = '/mnt/nas-imperatore/datasets_SINS/CODa'
    odom = load_odometry(a.odom); gt, ign, frames, _ = D.CE.build_gt(a.gt, odom, a)
    pred, _, _ = load_obstacles(a.run, None); pred, _, _ = D.CE.filter_pred(pred, ign, frames, odom, D.CE.odom_ground_z(a.odom), a)
    raw = pd.read_csv(a.gt, keep_default_na=False); raw = raw[raw.track_id != -1]; cls = raw.groupby('track_id')['class'].first().to_dict()
    fov = {i: (g.t_ns.to_numpy() / 1e9, (g.in_fov.astype(str) == 'True').to_numpy()) for i, g in raw.sort_values('t_ns').groupby('track_id')}
    cfg = EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg)
    TT, TB = tracks(run)
    from person_misses import boxes, at, contains
    DT, DB = boxes(run, '/sins/dbscan_detector/fused/detections3d')
    # tracker log: wall clock; map to bag time by the first tracks stamp vs first 'tick timing' wall time is unreliable -> keep raw lines per id
    logl = defaultdict(list)
    for l in open(logd / 'det.log', errors='ignore'):
        if '[tracker_node]' not in l: continue
        for m_ in re.finditer(r'#(\d+)', l): logl[int(m_.group(1))].append(re.sub(r'.*\[tracker_node\]: ', '', l.strip())[:160])
    own, prev_matched, open_ep = {}, {}, {}; C = Counter(); DK = Counter(); GAP = []; eps = []
    for tg, gts, preds in zip(grid, G, P):
        m, _ = _match(gts, preds, 1.0); mi = {i: j for i, j, _ in m}; pj = {preds[j][0]: gts[i][0] for i, j, _ in m}
        for i, (gid, x, y, _) in enumerate(gts):
            if cls.get(gid) != 'Pedestrian': continue
            ft, fv = fov[gid]; inf = bool(fv[int(np.argmin(np.abs(ft - tg)))])
            if i in mi:
                if gid in open_ep: e = open_ep.pop(gid); e['back_same'] = preds[mi[i]][0] == e['track']
                own[gid] = preds[mi[i]][0]; prev_matched[gid] = True; continue
            if gid in open_ep or (prev_matched.get(gid) and not inf):
                dets = at(DT, DB, tg); others = [(g2[1], g2[2]) for g2 in gts if g2[0] != gid and cls.get(g2[0]) == 'Pedestrian']
                near = [b for b in dets if np.hypot(b[0] - x, b[1] - y) <= 1.0 or contains(b, x, y)]
                if not near: dk = 'no det'
                elif any(any(contains(b, ox, oy, 0.2) for ox, oy in others) for b in near): dk = 'det shared with another person'
                elif any(max(b[2], b[3]) > 1.2 for b in near): dk = 'det > 1.2 m'
                else:
                    dk = 'own det'; T0 = own.get(gid)
                    ix = np.searchsorted(TT, tg + 1e-6) - 1
                    while ix >= 0 and T0 not in TB[ix]: ix -= 1
                    if ix >= 0:
                        b0 = min(near, key=lambda b: np.hypot(b[0] - x, b[1] - y)); tr = TB[ix][T0]
                        GAP.append(dict(d=float(np.hypot(b0[0] - tr[0], b0[1] - tr[1])), age=float(tg - TT[ix]), state=tr[2],
                                        long=float(max(b0[2], b0[3])), dlabel=b0[5]))
                DK[dk] += 1
            if gid in open_ep: open_ep[gid]['ticks'] += 1
            if not prev_matched.get(gid) or inf: prev_matched[gid] = False; continue
            prev_matched[gid] = False   # first unmatched tick of an episode
            T = own[gid]; pr = {p[0]: p for p in preds}
            if T in pr:
                kind = 'stolen' if T in pj else 'pub_far'
            else:
                ix = np.searchsorted(TT, tg + 1e-6) - 1; tb = TB[ix] if ix >= 0 else {}
                kind = f'unpub:{tb[T][2] or "?"}' if T in tb else 'gone'
            C[kind] += 1
            e = dict(t=tg, gid=int(gid), track=int(T), kind=kind, ticks=1, back_same=None, last_log=logl.get(int(T), [])[-3:]); eps.append(e); open_ep[gid] = e
    return dict(arm=arm, k=k, counts=dict(C), det_kinds=dict(DK), gap=GAP, episodes=eps)


def main():
    with ProcessPoolExecutor(6) as ex: R = list(ex.map(one, [(a, k) for a in ('B0', 'SLG') for k in (1, 2, 3)]))
    out = REPO / 'eval/results/dev/scanleaf/lost_group_tracks'; json.dump(R, open(out.with_suffix('.json'), 'w'), default=float, indent=1)
    L = ['# 16_w1: person tracks lost out of the camera FOV, first unmatched tick (B0 vs SLG, 3 reps summed)', '']
    for a in ('B0', 'SLG'):
        S = Counter()
        for r in R:
            if r['arm'] == a: S.update(r['counts'])
        L.append(f'- {a}: episodes {sum(S.values())} | ' + ', '.join(f'{k} {v}' for k, v in S.most_common()))
        E = [e for r in R if r['arm'] == a for e in r['episodes']]; tk = np.array([e['ticks'] for e in E])
        L.append(f'  unmatched ticks per episode (until matched again or end): total {tk.sum()}, median {np.median(tk):.0f}, p75 {np.percentile(tk, 75):.0f}, '
                 f'p90 {np.percentile(tk, 90):.0f}; re-acquired {sum(e["back_same"] is not None for e in E)} (same track {sum(bool(e["back_same"]) for e in E)})')
        DK = Counter()
        for r in R:
            if r['arm'] == a: DK.update(r['det_kinds'])
        L.append('  detector at the unmatched ticks: ' + ', '.join(f'{k} {v}' for k, v in DK.most_common()))
        G_ = [g for r in R if r['arm'] == a for g in r['gap']]
        if G_:
            d = np.array([g['d'] for g in G_]); ag = np.array([g['age'] for g in G_])
            L.append(f'  own det vs last track position: n {len(d)}, dist median {np.median(d):.2f} p75 {np.percentile(d, 75):.2f} p90 {np.percentile(d, 90):.2f} m; '
                     f'track last seen median {np.median(ag):.2f} s ago; track state ' + str(Counter(g['state'] for g in G_).most_common(4)) +
                     f'; det long side median {np.median([g["long"] for g in G_]):.2f}; det sources ' + str(Counter(g['dlabel'] for g in G_).most_common(3)))
        for kd in ('gone', 'unpub:static', 'unpub:dynamic', 'stolen'):
            t2 = [e['ticks'] for e in E if e['kind'] == kd]
            if t2: L.append(f'    {kd}: n {len(t2)}, ticks total {sum(t2)}, median {np.median(t2):.0f}')
    L.append('\nLast tracker log lines of the lost track ids (gone), most frequent patterns:')
    for a in ('B0', 'SLG'):
        P_ = Counter(re.sub(r'\d+(\.\d+)?', 'N', e['last_log'][-1])[:110] for r in R if r['arm'] == a for e in r['episodes'] if e['kind'] == 'gone' and e['last_log'])
        L.append(f'  {a}: ' + ' || '.join(f'{v}x {k}' for k, v in P_.most_common(5)))
    out.with_suffix('.md').write_text('\n'.join(L) + '\n'); print('\n'.join(L))


if __name__ == '__main__':
    main()
