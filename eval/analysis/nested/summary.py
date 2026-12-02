#!/usr/bin/env python3
"""Summary of nested_boxes.py outputs per dataset: share of frames / boxes with IoV > 0.5 and > 0.9, pair types."""
import json, glob, os, collections
O = os.path.join(os.path.dirname(__file__), 'out')
def grp(c):
    c = (c or '').lower()
    return 'person' if c in ('person', 'pedestrian') else ('vehicle' if c in ('car', 'truck', 'bus', 'motorcycle') else ('bike' if c in ('bicycle',) else ('none' if not c else 'other')))
def dsname(ds, it):
    if ds == 'coda_new': return 'CODa unseen 2/3/18'
    if ds == 'coda': return 'CODa exposed 11/12' if it.startswith(('11_', '12_')) else 'CODa dev 0/10/16'
    return {'lab': 'lab', 'kitti': 'KITTI', 'jrdb': 'JRDB', 'doals': 'DOALS'}[ds]
S = collections.defaultdict(lambda: dict(runs=0, frames=0, boxes=0, f5=0, f9=0, i5=0, i9=0, pairs=[]))
for f in sorted(glob.glob(O + '/*.json')):
    ds, it = os.path.basename(f)[:-5].split('__'); d = json.load(open(f)); s = S[dsname(ds, it)]
    s['runs'] += 1; s['frames'] += d['frames']; s['boxes'] += d['boxes']; s['f5'] += d['frames_iov05']; s['f9'] += d['frames_iov09']
    s['i5'] += d['inner_iov05']; s['i9'] += d['inner_iov09']; s['pairs'] += d['pairs']
out = {}
for k, s in S.items():
    P = s['pairs']; n = len(P) or 1
    dup = sum(1 for p in P if p['in_area'] / max(p['out_area'], 1e-6) > 0.5)
    st = collections.Counter((p['in_state'][:2], p['out_state'][:2]) for p in P).most_common(5)
    cl = collections.Counter((grp(p['in_cls']), grp(p['out_cls'])) for p in P).most_common(6)
    same_cls = sum(1 for p in P if p['in_cls'] and p['in_cls'] == p['out_cls'])
    out[k] = dict(runs=s['runs'], frames=s['frames'], boxes=s['boxes'],
                  frames_pct_iov05=round(100*s['f5']/max(s['frames'], 1), 2), frames_pct_iov09=round(100*s['f9']/max(s['frames'], 1), 2),
                  boxes_pct_inner_iov05=round(100*s['i5']/max(s['boxes'], 1), 3), boxes_pct_inner_iov09=round(100*s['i9']/max(s['boxes'], 1), 3),
                  pairs=len(P), similar_size_pct=round(100*dup/n, 1), same_class_pct=round(100*same_cls/n, 1),
                  states_in_out=st, classes_in_out=cl)
    print(k, json.dumps(out[k]))
json.dump(out, open(os.path.join(os.path.dirname(__file__), 'summary.json'), 'w'), indent=1)
