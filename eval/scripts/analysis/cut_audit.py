#!/usr/bin/env python3
"""V7d follow-up (user 11/12): of the objects the on-time scan leaf CUT (SLXR runs, Dell, scanleaf4_dell), how many were really
merged wrongly before the cut? Pure analysis of the run logs (det.log 'yolo_refine: ACCEPTED ... fused obj BEFORE cut: pos size')
and the CODa GT of the window. Log times are wall clock (1x replay): offset to bag time found by maximising the number of
cuts whose leaf centre has a published fused detection within 0.3 m at the same scan (search +-3 s, step 20 ms, around player start - first scan).
Per cut, with the GT agents (any class, all states) at the nearest annotated frame:
  n_in      GT agents whose centre lies within the pre-cut footprint (axis box of pos +- size/2, + 0.1 m)
  host      the GT agent nearest the leaf centre (<= 0.7 m), if any
  class:  'two+ agents' (n_in >= 2) | 'agent + clutter' (host, pre-cut long side > host long side + 0.5 m or height > host h + 0.5)
          | 'already fit' (host, pre-cut within host + 0.5 m) | 'no GT agent' (no host within 0.7 m)
  leaf_smaller  leaf box footprint long side < pre-cut long side - 0.2 m (the cut can actually remove something horizontally)
-> eval/results/dev/scanleaf/cut_audit.{csv,md}"""
import re, sys
from pathlib import Path
import numpy as np, pandas as pd
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from rosbags.highlevel import AnyReader   # noqa: E402
from harness.ros_io import typestore   # noqa: E402


def fused(bag):
    """(bag time [s], xy array) of every fused detection message of the run."""
    out = []
    with AnyReader([bag], default_typestore=typestore()) as r:
        cs = [c for c in r.connections if c.topic == '/sins/dbscan_detector/fused/detections3d']
        for c, _, raw in r.messages(cs):
            m = r.deserialize(raw, c.msgtype)
            out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                        np.array([[d.bbox.center.position.x, d.bbox.center.position.y] for d in m.detections]).reshape(-1, 2)))
    return out
NR = Path('/mnt/nas-imperatore/datasets_SINS/derived')
RUN = NR / 'sins_final/dev/scanleaf4_dell/coda/SLXR'; W = NR / 'coda_windows'
OUT = Path(__file__).resolve().parents[3] / 'eval/results/dev/scanleaf'
WS = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']
win = lambda w: f'coda{w}' if '_' in w else f'coda0_{w}'
RX = re.compile(r'\[(\d+\.\d+)\] \[dbscan_detector_node\]: yolo_refine: ACCEPTED \((\w+) leaf \d+ class=(\w+), leaf_pos=\[([^\]]+)\] '
                r'leaf_size=\[([^\]]+)\]\) -> fused obj BEFORE cut: pos=\[([^\]]+)\] size=\[([^\]]+)\]')
f3 = lambda s: np.array([float(x) for x in s.split(',')])
rows = []
for w in WS:
    gt = pd.read_csv(W / f'{win(w)}_gt.csv', keep_default_na=False); gt = gt[gt.track_id != -1].copy()
    for c in ('x', 'y', 'z', 'l', 'w', 'h'): gt[c] = gt[c].astype(float)
    gt['t'] = gt.t_ns / 1e9; ts = np.sort(gt.t.unique()); byt = {t: g for t, g in gt.groupby('t')}
    for k in (1, 2, 3):
        d = RUN / f'{w}_r{k}'; tag = 'SLXR' if k == 1 else f'SLXRr{k}'
        logd = d / f'{tag}_v2_{win(w)}_logs'
        play = (logd / 'play.log').read_text(); p0 = float(re.search(r'\[(\d+\.\d+)\] \[rosbag2_player\]', play).group(1))
        cuts = [m.groups() for m in RX.finditer((logd / 'det.log').read_text())]
        C = pd.DataFrame([dict(wall=float(a), cam=b, cls=c, lp=f3(e), ls=f3(f), pp=f3(g), ps=f3(h)) for a, b, c, e, f, g, h in cuts])
        if C.empty: continue
        def near(t):
            i = np.clip(np.searchsorted(ts, t), 1, len(ts) - 1); return ts[i - 1] if t - ts[i - 1] < ts[i] - t else ts[i]
        F = fused(d / f'{tag}_v2_{win(w)}'); ft = np.array([f[0] for f in F])
        per = C.sample(min(300, len(C)), random_state=0)
        best, bo = -1, 0.0
        for off in np.arange(-3, 3.001, 0.02):
            base = p0 - ft[0] + off; hit = 0
            for r in per.itertuples():
                i = int(np.argmin(np.abs(ft - (r.wall - base)))); xy = F[i][1]
                hit += len(xy) > 0 and (np.hypot(xy[:, 0] - r.lp[0], xy[:, 1] - r.lp[1]) < 0.3).any()
            if hit > best: best, bo = hit, off
        best = round(100 * best / len(per))
        base_scan = p0 - ft[0] + bo
        base = base_scan
        for r in C.itertuples():
            tb = r.wall - base
            if tb < ts[0] - 0.2 or tb > ts[-1] + 0.2: continue
            g = byt[near(tb)]
            dx, dy = np.abs(g.x - r.pp[0]), np.abs(g.y - r.pp[1])
            n_in = int(((dx <= r.ps[0] / 2 + 0.1) & (dy <= r.ps[1] / 2 + 0.1)).sum())
            dl = np.hypot(g.x - r.lp[0], g.y - r.lp[1]); j = int(np.argmin(dl)) if len(g) else -1
            pl, ph = max(r.ps[0], r.ps[1]), r.ps[2]
            if n_in >= 2: kind = 'two+ agents'
            elif j < 0 or dl.iloc[j] > 0.7: kind = 'no GT agent'
            else:
                hl, hh = max(g.l.iloc[j], g.w.iloc[j]), g.h.iloc[j]
                kind = 'agent + clutter' if (pl > hl + 0.5 or ph > hh + 0.5) else 'already fit'
            rows.append(dict(w=w, rep=k, off=round(bo, 1), align_hits=best, cls=r.cls, kind=kind, n_in=n_in,
                             pre_long=round(pl, 2), leaf_long=round(max(r.ls[0], r.ls[1]), 2),
                             leaf_smaller=max(r.ls[0], r.ls[1]) < pl - 0.2))
    print(w, 'done', file=sys.stderr)
df = pd.DataFrame(rows); OUT.mkdir(parents=True, exist_ok=True); df.to_csv(OUT / 'cut_audit.csv', index=False)
L = [f'cuts (ACCEPTED on-time leaves) per rep: {len(df) / 3:.0f}; alignment: % of sampled cuts with a fused detection within 0.3 m at the aligned scan, min over reps: '
     + ', '.join(f'{w}:{g.align_hits.min()}' for w, g in df.groupby('w'))]
for c, g in [('all', df), ('person', df[df.cls == 'person']), ('car/vehicle', df[df.cls.isin(['car', 'truck', 'bus'])]),
             ('bicycle', df[df.cls == 'bicycle'])]:
    if len(g): L.append(f'{c}: n/rep {len(g) / 3:.0f} | ' + ', '.join(f'{k} {100 * v / len(g):.0f}%' for k, v in g.kind.value_counts().items())
                        + f' | leaf narrower than pre-cut by >0.2 m: {100 * g.leaf_smaller.mean():.0f}%')
L.append('already-fit share per window: ' + ', '.join(f'{w} {100 * (g.kind == "already fit").mean():.0f}%' for w, g in df.groupby('w')))
(OUT / 'cut_audit.md').write_text('\n'.join(L) + '\n'); print('\n'.join(L))
