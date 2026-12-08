#!/usr/bin/env python3
"""Where are the missed persons lost? (laptop request 07/12, item B; scoring only, existing S2 finals)
CODa dev (9 windows) + unseen 2/3/18 (9 windows), S2 reps 1-3 (selected run per <item>_r<k>/selected.json), e3 view exactly as
the finals (coda_eval.py build_gt + filter_pred with the config stored in each S2 e3 JSON; merged level, 1 m Hungarian match on
the 10 Hz grid = harness.metrics.evaluate). Every GT row of class Pedestrian (range <= 20 m, npts >= 1: the e3 rules) that is a
FN is classified by the pipeline stage where it is lost, checked from the output backwards (first that applies):
  6 swallowed   a published D/PD box contains the GT centre, or a published D/PD within 1 m was matched to another GT (one box
                for two agents)
  5 displaced   a published D/PD centre within 1-2.5 m (published, but beyond the 1 m gate)
  4 static      a /sins/tracker/tracks track with state 'static' within 1 m / box containing the centre (published as static)
  3 unpublished a dynamic/PD track on /sins/tracker/tracks within 1 m that is not on the obstacle topic this tick (gates of the
                obstacle publisher). Tracks the tracker does not publish at all (unconfirmed) are not visible: they fall in 2
  2 no track    a fused detection (/sins/dbscan_detector/fused/detections3d) within 1 m or containing the centre, no track
  1 no detection nothing within 1 m
Messages: the latest at or before the grid time within 0.3 s (as sample_pred's max_pred_age). In/out of the camera FOV from the
GT row's in_fov (nearest annotation of that id).
-> eval/results/final_v2/analysis/person_misses_7dec.{json,md}"""
import argparse, json, sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import pandas as pd
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'eval'))
import coda_eval as CE   # noqa: E402
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match   # noqa: E402
from harness.ros_io import load_obstacles, load_odometry, typestore   # noqa: E402
from harness.tracks import objects   # noqa: E402
from rosbags.highlevel import AnyReader   # noqa: E402
N = Path('/mnt/nas-imperatore/datasets_SINS/derived'); W = N / 'coda_windows'; F = REPO / 'eval/results/final_v2'
DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); NEW = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
CAUSES = {1: 'no detection', 2: 'detected, no track', 3: 'track not published', 4: 'published as static', 5: 'displaced (1-2.5 m)', 6: 'swallowed / merged'}
MAXAGE = 0.3


def boxes(bag, topic):
    """-> sorted stamps [s], list of arrays (x, y, l, w, yaw, label) per message; label = results[0].class_id."""
    T, B = [], []
    with AnyReader([Path(bag)], default_typestore=typestore()) as r:
        for c, _, raw in r.messages([c for c in r.connections if c.topic == topic]):
            m = r.deserialize(raw, c.msgtype); rows = []
            for d in m.detections:
                q = d.bbox.center.orientation; yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                rows.append((d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size.x, d.bbox.size.y, yaw,
                             d.results[0].hypothesis.class_id if d.results else ''))
            T.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9); B.append(rows)
    o = np.argsort(T); return np.array(T)[o], [B[i] for i in o]


def at(T, B, t):
    i = np.searchsorted(T, t + 1e-6) - 1
    return B[i] if i >= 0 and t - T[i] <= MAXAGE else []


def contains(b, x, y, margin=0.0):
    c, s = np.cos(b[4]), np.sin(b[4]); dx, dy = x - b[0], y - b[1]
    return abs(c * dx + s * dy) <= b[2] / 2 + margin and abs(-s * dx + c * dy) <= b[3] / 2 + margin


def one(job):
    split, w, k = job
    ds = 'coda' if split == 'dev' else 'coda_new'; c = w if '_' in w else f'0_{w}'
    t = 'S2' if k == 1 else f'S2r{k}'; sel = N / f'sins_final_v2/{ds}/{w}_r{k}/selected.json'
    rr = sel.exists() and json.load(open(sel)).get('use') == 'rerun'
    run = N / f'sins_final_v2/{ds}/{w}_r{k}{"_rerun" if rr else ""}/{t}_v2_coda{c}'
    cfgj = json.load(open(F / ds / 'e3' / f'{t}_{w}{"_rerun" if rr else ""}.json'))
    a = argparse.Namespace(**cfgj['config']); a.gt = str(W / f'coda{c}_gt.csv'); a.odom = str(W / f'coda{c}_odom'); a.run = str(run)
    odom = load_odometry(a.odom); gt, ign, frames, _ = CE.build_gt(a.gt, odom, a)
    pred, _, _ = load_obstacles(a.run, None); pred, _, _ = CE.filter_pred(pred, ign, frames, odom, CE.odom_ground_z(a.odom), a)
    raw = pd.read_csv(a.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    fov = {i: (g['t_ns'].to_numpy() / 1e9, (g['in_fov'].astype(str) == 'True').to_numpy()) for i, g in raw.sort_values('t_ns').groupby('track_id')}
    cfg = EvalConfig(match_dist=a.match_dist, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg)
    po = objects(pred); pbox = {(int(tt), int(i)): (x, y, l, ww, yw) for tt, i, x, y, l, ww, yw in
                                zip(po['t_ns'], po['track_id'], po['x'], po['y'], po['l'], po['w'], po['yaw'])}
    pt = np.unique(po['t_ns'].to_numpy()) if len(po) else np.array([], int)
    TT, TB = boxes(run, '/sins/tracker/tracks'); DT, DB = boxes(run, '/sins/dbscan_detector/fused/detections3d')
    cnt = Counter(); n_person = Counter(); fn_person = Counter(); fn_all = 0
    for kk, (tg, gts, preds) in enumerate(zip(grid, G, P)):
        m, d = _match(gts, preds, cfg.match_dist); mg = {i for i, _, _ in m}; mp = {j: i for i, j, _ in m}
        fn_all += len(gts) - len(m)
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        for i, (gid, x, y, _) in enumerate(gts):
            if cls.get(gid) != 'Pedestrian': continue
            ft, fv = fov[gid]; inf = bool(fv[int(np.argmin(np.abs(ft - tg)))]); f = 'in' if inf else 'out'
            n_person[f] += 1
            if i in mg: continue
            fn_person[f] += 1
            dd = [np.hypot(p[1] - x, p[2] - y) for p in preds]
            cause = None
            for j, p in enumerate(preds):
                b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
                if (b and contains((b[0], b[1], b[2], b[3], b[4]), x, y)) or (dd[j] <= cfg.match_dist and j in mp and mp[j] != i):
                    cause = 6; break
            if cause is None and any(1.0 < q <= 2.5 for q in dd): cause = 5
            if cause is None:
                tr = [b for b in at(TT, TB, tg) if np.hypot(b[0] - x, b[1] - y) <= 1.0 or contains(b, x, y)]
                if any(b[5] == 'static' for b in tr): cause = 4
                elif tr: cause = 3
            if cause is None:
                de = [b for b in at(DT, DB, tg) if np.hypot(b[0] - x, b[1] - y) <= 1.0 or contains(b, x, y)]
                cause = 2 if de else 1
            cnt[(f, cause)] += 1
    ref = cfgj['metrics']['merged']['fn']
    if fn_all != ref: print('FN MISMATCH', split, w, k, fn_all, ref, flush=True)
    return dict(split=split, window=w, rep=k, run=str(run), fn_check=dict(here=fn_all, json=ref), person_rows=dict(n_person), person_fn=dict(fn_person),
                causes={f'{f}:{c_}': n for (f, c_), n in cnt.items()})


def main():
    jobs = [('dev', w, k) for w in DEV for k in (1, 2, 3)] + [('unseen', w, k) for w in NEW for k in (1, 2, 3)]
    with ProcessPoolExecutor(int(sys.argv[1]) if len(sys.argv) > 1 else 4) as ex: R = list(ex.map(one, jobs))
    out = dict(rule=__doc__, causes=CAUSES, runs=R, summary={})
    md = ['# Missed persons by cause, S2 finals CODa (e3, merged, 3 reps; person = GT class Pedestrian)', '', __doc__.split('\n', 1)[1].split('->')[0].strip(), '']
    for split in ('dev', 'unseen', 'all'):
        rs = [r for r in R if split == 'all' or r['split'] == split]
        S = {}
        for f in ('in', 'out', 'all'):
            fs = ('in', 'out') if f == 'all' else (f,)
            rows = sum(r['person_rows'].get(x, 0) for r in rs for x in fs); fn = sum(r['person_fn'].get(x, 0) for r in rs for x in fs)
            c = {CAUSES[cc]: sum(r['causes'].get(f'{x}:{cc}', 0) for r in rs for x in fs) for cc in CAUSES}
            S[f] = dict(person_rows=rows, fn=fn, fn_share=fn / rows if rows else None, causes=c,
                        cause_share={k: v / fn if fn else None for k, v in c.items()})
        out['summary'][split] = S
        md += [f'## {split} ({len(rs)} runs = windows x 3 reps; counts summed over reps)', '',
               '| FOV | person rows | FN (share) | ' + ' | '.join(CAUSES.values()) + ' |', '|' + '---|' * (3 + len(CAUSES))]
        for f in ('in', 'out', 'all'):
            s = S[f]; md.append(f"| {f} | {s['person_rows']} | {s['fn']} ({100 * (s['fn_share'] or 0):.1f}%) | " +
                                ' | '.join(f"{s['causes'][v]} ({100 * (s['cause_share'][v] or 0):.0f}%)" for v in CAUSES.values()) + ' |')
        md.append('')
    o = REPO / 'eval/results/final_v2/analysis/person_misses_7dec'
    json.dump(out, open(o.with_suffix('.json'), 'w'), indent=1, default=float); o.with_suffix('.md').write_text('\n'.join(md) + '\n')
    print('\n'.join(md))


if __name__ == '__main__':
    main()
