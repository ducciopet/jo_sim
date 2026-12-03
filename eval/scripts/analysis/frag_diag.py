#!/usr/bin/env python3
"""Why are CODa vehicles fragmented? (user 3/12) For every annotated vehicle (range <= 20 m, npts >= 1) with >= 2 fused detection
centres inside its footprint (+0.3 m, same rule as det_quality 'fragmented'), describe each piece:
  src (sensors that built it: L lidar, F/S depth of front/stereo cam, YF/YS YOLO leaves), yolo class (refined) or none,
  points, footprint area, fraction of the piece's footprint inside the GT, and whether it is nested in the largest piece (IoV >= 0.5).
usage: frag_diag.py --out x.json <run_bag>:<gt.csv> ...   (read-only)"""
import sys, json, math, csv, collections, argparse
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent)); from det_quality import rect, clip, area, inside, grp
def load(run):
    from rosbags.highlevel import AnyReader
    D = {}
    with AnyReader([Path(run)]) as r:
        cs = [c for c in r.connections if c.topic == '/sins/dbscan_detector/fused/detections3d']
        for con, t, raw in r.messages(connections=cs):
            m = r.deserialize(raw, con.msgtype); st = m.header.stamp.sec*10**9 + m.header.stamp.nanosec; L = []
            for d in m.detections:
                q = d.bbox.center.orientation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); b = d.bbox
                src = d.results[0].hypothesis.class_id; npts = int(d.results[0].hypothesis.score)
                cls = d.results[1].hypothesis.class_id if len(d.results) > 1 else ''
                L.append(dict(b=(b.center.position.x, b.center.position.y, yaw, b.size.x, b.size.y), z=b.size.z, src=src, n=npts, cls=cls))
            D[st] = L
    return D
def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out'); ap.add_argument('pairs', nargs='+'); a = ap.parse_args()
    C = collections.Counter(); P = collections.Counter(); ex = collections.defaultdict(list)
    for pr in a.pairs:
        run, gt = pr.split(':'); D = load(run); ds = np.array(sorted(D), dtype=np.int64)
        rows = [r for r in csv.DictReader(open(gt)) if int(r['track_id']) >= 0 and float(r['range'] or 99) <= 20 and int(float(r['npts'] or 0)) >= 1 and grp(r['class']) == 'vehicle']
        for g in rows:
            t = int(g['t_ns']); k = int(np.argmin(np.abs(ds - t)))
            if abs(int(ds[k]) - t) > 0.15e9: continue
            x, y, yaw, l, w = (float(g[c]) for c in ('x', 'y', 'yaw', 'l', 'w')); fov = 'in' if g['in_fov'] == 'True' else 'out'
            gp = rect(x, y, yaw, l, w)
            fr = [d for d in D[int(ds[k])] if inside(d['b'][0], d['b'][1], x, y, yaw, l, w, 0.3)]
            C[fov, 'n'] += 1
            if len(fr) < 2: continue
            C[fov, 'frag'] += 1; C[fov, f'pieces_{min(len(fr),5)}'] += 1
            fr.sort(key=lambda d: -d['b'][3]*d['b'][4]); big = fr[0]; bp = rect(*big['b'])
            C[fov, 'largest_has_class'] += bool(big['cls'])
            C[fov, 'largest_cover_gt'] += (area(clip(gp, bp)) / (l*w) >= 0.5)
            ncls = sum(bool(d['cls']) for d in fr); C[fov, f'classed_pieces_{min(ncls,2)}'] += 1
            for d in fr[1:]:
                dp = rect(*d['b']); ar = d['b'][3]*d['b'][4]
                inGT = area(clip(dp, gp)) / max(ar, 1e-6); nest = area(clip(dp, bp)) / max(ar, 1e-6)
                tags = [fov, 'cls' if d['cls'] else 'nocls', 'L' if 'L' in d['src'].split('+') else 'noL', 'small' if (d['n'] < 30 or ar < 0.5) else 'big',
                        'nested' if nest >= 0.5 else 'side', 'inGT' if inGT >= 0.5 else 'outGT']
                P['|'.join(tags)] += 1; P[fov, 'extra'] += 1
                for i, tg in enumerate(tags[1:]): P[fov, tg] += 1
                if len(ex[fov]) < 15: ex[fov].append(dict(gt=(round(l,1), round(w,1)), big=(big['src'], big['cls'], big['n'], round(big['b'][3],1), round(big['b'][4],1)),
                                                         piece=(d['src'], d['cls'], d['n'], round(d['b'][3],1), round(d['b'][4],1)), inGT=round(inGT,2), nested=round(nest,2)))
    res = {'gt': {f'{k[0]}|{k[1]}': v for k, v in C.items()}, 'pieces': {('|'.join(k) if isinstance(k, tuple) else k): v for k, v in P.items()}, 'examples': ex}
    for fov in ('in', 'out'):
        n, f = C[fov, 'n'], C[fov, 'frag']; e = P[fov, 'extra'] or 1
        print(f'== vehicles {fov} FOV: {n} GT boxes, fragmented {f} ({100*f/max(n,1):.1f}%), pieces 2/3/4/5+: ' + '/'.join(str(C[fov, f"pieces_{i}"]) for i in (2,3,4,5)))
        print(f'   largest piece: has YOLO class {100*C[fov,"largest_has_class"]/max(f,1):.0f}%, covers >= half the GT {100*C[fov,"largest_cover_gt"]/max(f,1):.0f}%;  classed pieces 0/1/2+: ' + '/'.join(str(C[fov, f"classed_pieces_{i}"]) for i in (0,1,2)))
        print(f'   extra pieces {P[fov,"extra"]}: ' + ', '.join(f'{tg} {100*P[fov,tg]/e:.0f}%' for tg in ('cls', 'nocls', 'L', 'noL', 'small', 'big', 'nested', 'side', 'inGT', 'outGT')))
        top = sorted(((v, k) for k, v in P.items() if isinstance(k, str) and k.startswith(fov + '|')), reverse=True)[:6]
        for v, k in top: print(f'     {100*v/e:4.0f}%  {k}')
    if a.out: json.dump(res, open(a.out, 'w'), indent=1, default=str)
main()
