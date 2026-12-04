#!/usr/bin/env python3
"""Does the tall/low column split (dbscan_detector splitTallColumns: split_height 0.7 m above the floor plane, tall part must
reach 1.0 m, column margin 0.15 m) cut vehicles into pieces? (user 4/12)

Fingerprint test on recorded fused detections (no rerun needed): the split puts a horizontal cut at 0.7 m above the local
floor. If it is a cause of vehicle fragmentation, pieces of fragmented vehicles show a STACKED pair: a low piece whose top
is near 0.7 m and an upper piece whose bottom is near 0.7 m, with overlapping footprints. Heights are taken relative to the
GT box bottom (CODa GT z is the box centre), which stands in for SINS's floor plane (+-0.1 m).
For each GT vehicle/person/bike frame (range <= 20 m, >= 1 point) with >= 2 detection centres inside the GT box (+0.3 m):
  stacked       : some pair with overlapping footprints and one piece entirely above the other (gap or touch at <= 0.15 m)
  cut_at_split  : a stacked pair whose boundary (lower top / upper bottom, mean) lies in [0.55, 0.85] m above the GT bottom
  side_by_side  : no stacked pair
Also histograms of piece bottoms and tops relative to the GT bottom (0.1 m bins).
usage: split_fingerprint.py --runs <run bag> ... --gts <gt.csv> ... [--out x.json]   (runs and gts in the same order)"""
import argparse, json, math, collections, csv
from pathlib import Path
import numpy as np
from det_quality import inside, rect, area, clip, grp

def load(run, topic='/sins/dbscan_detector/fused/detections3d'):
    from rosbags.highlevel import AnyReader
    dets = {}
    with AnyReader([Path(run)]) as r:
        cs = [c for c in r.connections if c.topic == topic]
        for con, t, raw in r.messages(connections=cs):
            m = r.deserialize(raw, con.msgtype); st = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            L = []
            for d in m.detections:
                q = d.bbox.center.orientation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); b = d.bbox
                L.append((b.center.position.x, b.center.position.y, yaw, b.size.x, b.size.y, b.center.position.z, b.size.z))
            dets[st] = L
    return dets

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--runs', nargs='+'); ap.add_argument('--gts', nargs='+'); ap.add_argument('--out')
    a = ap.parse_args()
    BD = collections.defaultdict(collections.Counter); C = collections.defaultdict(collections.Counter); HB = collections.defaultdict(collections.Counter); HT = collections.defaultdict(collections.Counter)
    for run, gt in zip(a.runs, a.gts):
        dets = load(run); ds = np.array(sorted(dets), dtype=np.int64)
        for g in csv.DictReader(open(gt)):
            if int(g['track_id']) < 0 or float(g['range'] or 99) > 20 or int(float(g['npts'] or 0)) < 1: continue
            t = int(g['t_ns']); k = int(np.argmin(np.abs(ds - t)))
            if abs(int(ds[k]) - t) > 0.15e9: continue
            x, y, z, l, w, h, yaw = (float(g[c]) for c in ('x', 'y', 'z', 'l', 'w', 'h', 'yaw'))
            key = (grp(g['class']), 'in' if g['in_fov'] == 'True' else 'out')
            P = [d for d in dets[int(ds[k])] if inside(d[0], d[1], x, y, yaw, l, w, 0.3)]
            if len(P) < 2: continue
            g0 = z - h / 2
            for kk in (key, (key[0], 'all')):
                C[kk]['fragmented'] += 1
            stacked = cut = False
            for i in range(len(P)):
                for j in range(len(P)):
                    if i == j: continue
                    lo, hi = P[i], P[j]
                    lo_top, hi_bot = lo[5] + lo[6] / 2, hi[5] - hi[6] / 2
                    if hi_bot < lo_top - 0.15 or hi[5] <= lo[5]: continue           # hi must sit above lo
                    if area(clip(rect(*lo[:5]), rect(*hi[:5]))) <= 0: continue       # footprints must overlap
                    stacked = True; bnd = 0.5 * (lo_top + hi_bot) - g0
                    BD[key[0]][round(math.floor(bnd * 10) / 10, 1)] += 1
                    if 0.55 <= 0.5 * (lo_top + hi_bot) - g0 <= 0.85: cut = True
            for d in P:
                b, tp = d[5] - d[6] / 2 - g0, d[5] + d[6] / 2 - g0
                HB[key[0]][round(math.floor(b * 10) / 10, 1)] += 1; HT[key[0]][round(math.floor(tp * 10) / 10, 1)] += 1
            for kk in (key, (key[0], 'all')):
                C[kk]['stacked'] += stacked; C[kk]['cut_at_split'] += cut; C[kk]['side_by_side'] += not stacked
    out = {}
    for kk, c in sorted(C.items()):
        n = c['fragmented']
        out['|'.join(kk)] = dict(fragmented_frames=n, stacked=round(100 * c['stacked'] / n, 1), cut_at_split=round(100 * c['cut_at_split'] / n, 1),
                                 side_by_side=round(100 * c['side_by_side'] / n, 1))
        print('|'.join(kk), out['|'.join(kk)])
    for g in ('vehicle', 'person'):
        if HB[g]:
            print(g, 'piece bottoms above GT bottom [m]:', {k: HB[g][k] for k in sorted(HB[g]) if -0.5 <= k <= 2.0})
            print(g, 'piece tops    above GT bottom [m]:', {k: HT[g][k] for k in sorted(HT[g]) if -0.5 <= k <= 2.5})
            print(g, 'stacked-pair boundary above GT bottom [m]:', {k: BD[g][k] for k in sorted(BD[g]) if -0.5 <= k <= 2.5})
        out[g + '_hist'] = dict(bottoms={str(k): v for k, v in sorted(HB[g].items())}, tops={str(k): v for k, v in sorted(HT[g].items())}, boundary={str(k): v for k, v in sorted(BD[g].items())})
    if a.out: json.dump(out, open(a.out, 'w'), indent=1)

if __name__ == '__main__':
    main()
