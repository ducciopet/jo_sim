#!/usr/bin/env python3
"""Do fused detections swallow NEIGHBOURING agents? (step-1c diagnosis, user OK 5/12)
Step 1c (fusion_late_leaves_no_cut) lets a late YOLO leaf absorb the LiDAR fragments under its mask and refits one box on
all of them. If the mask spans two agents (a person and the bike next to them, two people walking side by side, a person in
front of a car) the refit box covers both. Fingerprint, per fused detection in each annotated frame (nearest scan <= 0.15 s):
  multi : the detection footprint contains the centres of >= 2 distinct annotated agents (range <= R, npts >= 1, any class)
Counts per run: detections, multi detections, and the class pair of the two nearest-to-centre agents (sorted), split by
whether the first agent is in the camera FOV. Plus agents_in_multi: annotated agent-frames whose centre is in a multi box.
usage: multi_agent_boxes.py --run <bag> --gt <gt.csv> [--range 20] --out x.json ;  --pool a.json ... (sums)"""
import argparse, json, math, collections, csv
from pathlib import Path
import numpy as np
from det_quality import inside, grp
from split_fingerprint import load

def analyse(run, gt_csv, R):
    dets = load(run); ds = np.array(sorted(dets), dtype=np.int64)
    byf = collections.defaultdict(list)
    for g in csv.DictReader(open(gt_csv)):
        if int(g['track_id']) < 0 or float(g['range'] or 99) > R or int(float(g['npts'] or 0)) < 1: continue
        byf[int(g['t_ns'])].append(g)
    C = collections.Counter()
    for t, G in byf.items():
        k = int(np.argmin(np.abs(ds - t)))
        if abs(int(ds[k]) - t) > 0.15e9: continue
        C['frames'] += 1; C['agent_frames'] += len(G)
        for d in dets[int(ds[k])]:
            C['dets'] += 1
            ins = []
            for g in G:
                x, y = float(g['x']), float(g['y'])
                if inside(x, y, d[0], d[1], d[2], d[3], d[4], 0.0): ins.append((math.hypot(x - d[0], y - d[1]), g))
            if len(ins) < 2: continue
            ins.sort(key=lambda e: e[0]); a, b = ins[0][1], ins[1][1]
            C['multi'] += 1; C['agents_in_multi'] += len(ins)
            fov = 'in' if a['in_fov'] == 'True' else 'out'
            C['pair|' + '+'.join(sorted((grp(a['class']), grp(b['class'])))) + '|' + fov] += 1
    return dict(C)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--run'); ap.add_argument('--gt'); ap.add_argument('--range', type=float, default=20.0)
    ap.add_argument('--out'); ap.add_argument('--pool', nargs='+')
    a = ap.parse_args()
    if a.pool:
        S = collections.Counter()
        for f in a.pool: S.update(json.load(open(f)))
        S = dict(sorted(S.items())); S['multi_per_1000_dets'] = round(1000 * S.get('multi', 0) / max(S.get('dets', 1), 1), 2)
        print(json.dumps(S)); return
    res = analyse(a.run, a.gt, a.range); print(json.dumps(res))
    if a.out: json.dump(res, open(a.out, 'w'), indent=1)

if __name__ == '__main__':
    main()
