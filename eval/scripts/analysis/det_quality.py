#!/usr/bin/env python3
"""DETECTION quality (before the tracker), CODa (user 2/12: every fusion change is kept only if the detection itself does not get worse).
Fused detections (/sins/dbscan_detector/fused/detections3d) vs every annotated agent (GT CSV: range <= R, npts >= 1), nearest detection frame
within 0.15 s of each annotated frame. Per GT box g (footprint, oriented):
  covered    : some detection centre inside g (+0.3 m), or g's centre inside a detection;
  one_good   : exactly one detection centre inside g (+0.3 m) and its BEV IoU with g >= 0.5;
  fragmented : >= 2 detection centres inside g (+0.3 m)          (one object split in several boxes);
  swallowed  : g's centre lies inside a detection whose footprint area > max(2 x g, g + 2 m^2) (an agent inside a bigger box);
  best_iou   : best BEV IoU of any detection with g.
Reported per class group (person / bike / vehicle) and in / out of the camera FOV (GT in_fov). Also: detections per frame.
usage: det_quality.py --run <run bag> --gt <window>_gt.csv [--range 20] --out x.json ;  det_quality.py --pool a.json ... [--label L]"""
import argparse, json, math, collections, csv
from pathlib import Path
import numpy as np
def area(P): return 0.5*abs(sum(P[i][0]*P[(i+1)%len(P)][1]-P[(i+1)%len(P)][0]*P[i][1] for i in range(len(P)))) if len(P) > 2 else 0.0
def clip(S, C):
    out = S
    for i in range(len(C)):
        a, b = C[i], C[(i+1) % len(C)]; inp = out; out = []
        if not inp: break
        side = lambda p: (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0])
        for j in range(len(inp)):
            p, q = inp[j], inp[(j+1) % len(inp)]; sp, sq = side(p), side(q)
            if sp >= 0: out.append(p)
            if (sp >= 0) != (sq >= 0): t = sp/(sp-sq); out.append((p[0]+t*(q[0]-p[0]), p[1]+t*(q[1]-p[1])))
    return out
def rect(x, y, yaw, l, w):
    c, s = math.cos(yaw), math.sin(yaw); return [(x+c*sx*l/2-s*sy*w/2, y+s*sx*l/2+c*sy*w/2) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
def inside(px, py, x, y, yaw, l, w, m):
    c, s = math.cos(yaw), math.sin(yaw); dx, dy = px-x, py-y
    return abs(dx*c+dy*s) <= l/2+m and abs(-dx*s+dy*c) <= w/2+m
def grp(c):
    c = c.lower(); return 'person' if c in ('pedestrian', 'person') else ('vehicle' if any(k in c for k in ('car', 'truck', 'vehicle', 'bus', 'van')) else ('bike' if any(k in c for k in ('bike', 'scooter', 'cycl', 'motor')) else 'other'))
def analyse(run, gt_csv, R, topic='/sins/dbscan_detector/fused/detections3d'):
    from rosbags.highlevel import AnyReader
    dets = {}
    with AnyReader([Path(run)]) as r:
        cs = [c for c in r.connections if c.topic == topic]
        for con, t, raw in r.messages(connections=cs):
            m = r.deserialize(raw, con.msgtype); st = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
            L = []
            for d in m.detections:
                q = d.bbox.center.orientation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); b = d.bbox
                L.append((b.center.position.x, b.center.position.y, yaw, b.size.x, b.size.y))
            dets[st] = L
    ds = np.array(sorted(dets), dtype=np.int64)
    rows = [r for r in csv.DictReader(open(gt_csv)) if int(r['track_id']) >= 0 and float(r['range'] or 99) <= R and int(float(r['npts'] or 0)) >= 1]
    C = collections.defaultdict(lambda: collections.Counter()); IOU = collections.defaultdict(list); nd = []
    byf = collections.defaultdict(list)
    for r in rows: byf[int(r['t_ns'])].append(r)
    for t, G in byf.items():
        k = int(np.argmin(np.abs(ds - t)))
        if abs(int(ds[k]) - t) > 0.15e9: continue
        D = dets[int(ds[k])]; nd.append(len(D))
        for g in G:
            x, y, yaw, l, w = (float(g[c]) for c in ('x', 'y', 'yaw', 'l', 'w'))
            key = (grp(g['class']), 'in' if g['in_fov'] == 'True' else 'out')
            frag = [d for d in D if inside(d[0], d[1], x, y, yaw, l, w, 0.3)]
            cov_by = [d for d in D if inside(x, y, *d, 0.0)]
            gp = rect(x, y, yaw, l, w); ga = l*w
            ious = []
            for d in frag + cov_by:
                dp = rect(*d); inter = area(clip(gp, dp)); ious.append(inter / max(ga + d[3]*d[4] - inter, 1e-6))
            best = max(ious, default=0.0)
            for kk in (key, (key[0], 'all'), ('all', key[1]), ('all', 'all')):
                c = C[kk]; c['n'] += 1
                c['covered'] += bool(frag or cov_by)
                c['fragmented'] += len(frag) >= 2
                c['one_good'] += (len(frag) == 1 and best >= 0.5)
                c['swallowed'] += any(d[3]*d[4] > max(2*ga, ga+2.0) for d in cov_by)
                c['frag_sum'] += len(frag); IOU[kk].append(best)
    out = {}
    for kk, c in C.items():
        n = c['n']; out['|'.join(kk)] = dict(n=n, covered=round(100*c['covered']/n, 2), one_good=round(100*c['one_good']/n, 2),
            fragmented=round(100*c['fragmented']/n, 2), swallowed=round(100*c['swallowed']/n, 2), frags_per_gt=round(c['frag_sum']/n, 3),
            mean_best_iou=round(float(np.mean(IOU[kk])), 3), _counts=dict(c))
    out['dets_per_frame'] = round(float(np.mean(nd)), 1) if nd else None
    return out
def pool(files):
    S = collections.defaultdict(collections.Counter); I = collections.defaultdict(list)
    for f in files:
        d = json.load(open(f))
        for k, v in d.items():
            if k == 'dets_per_frame': continue
            S[k].update(v['_counts']); I[k].append((v['mean_best_iou'], v['n']))
    out = {}
    for k, c in S.items():
        n = c['n']; out[k] = dict(n=n, covered=round(100*c['covered']/n, 2), one_good=round(100*c['one_good']/n, 2), fragmented=round(100*c['fragmented']/n, 2),
                                  swallowed=round(100*c['swallowed']/n, 2), frags_per_gt=round(c['frag_sum']/n, 3),
                                  mean_best_iou=round(sum(a*b for a, b in I[k])/max(sum(b for _, b in I[k]), 1), 3))
    return out
if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--run'); ap.add_argument('--gt'); ap.add_argument('--range', type=float, default=20.0)
    ap.add_argument('--out'); ap.add_argument('--pool', nargs='+'); ap.add_argument('--label', default=''); ap.add_argument('--topic', default='/sins/dbscan_detector/fused/detections3d')
    a = ap.parse_args()
    res = pool(a.pool) if a.pool else analyse(a.run, a.gt, a.range, a.topic)
    for k in sorted(res):
        if k != 'dets_per_frame': print(k, {x: res[k][x] for x in ('n', 'covered', 'one_good', 'fragmented', 'swallowed', 'frags_per_gt', 'mean_best_iou')})
    if a.out: json.dump(res, open(a.out, 'w'), indent=1)
