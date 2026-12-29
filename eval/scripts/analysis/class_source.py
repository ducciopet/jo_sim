#!/usr/bin/env python3
"""Which mechanism holds the class of the published still boxes (29/12): the rows of class_looks.py joined with the tracker's own log. anchor = the memory of the place (track_class_anchor_*) gave or gave back the class at least once
(the line is logged when it starts); a track can have more than one source. usage: class_source.py <runs dir of an arm> <looks csv.gz>"""
import glob, re, sys
import numpy as np, pandas as pd
D, F = sys.argv[1:3]; A = pd.read_csv(F); A['key'] = A.w + '#' + A.tid.astype(str); src = {}
for f in glob.glob(f'{D}/*_r1/*_logs/det.log'):
    w = f.split('/')[-3][:-3]
    for l in open(f, errors='replace'):
        m = re.search(r'track #(\d+): (class .* from the still-object anchor|first classification .* via (\S+)|inherited class)', l)
        if m: src.setdefault(f'{w}#{m[1]}', set()).add('anchor' if 'anchor' in m[2] else m[3] or 'handover')
A['src'] = ['+'.join(sorted(src.get(k, {'not logged'}))) for k in A.key]; A['anchor'] = A.src.str.contains('anchor'); A['mem'] = np.where(A.ago > 1.6, 'memory', 'fresh'); A['where'] = np.where(A.image, 'in image', 'outside')
t = lambda q, by: q.groupby(by + ['truth'], observed=True).agg(rows=('key', 'size'), tracks=('key', 'nunique')).unstack(fill_value=0).to_string()
print('by source of the class'); print(t(A, ['mem', 'src'])); print('\nanchor or not, in the image or not'); print(t(A, ['mem', 'where', 'anchor']))
B = A[(A.mem == 'memory')].copy(); B['share'] = pd.cut(B.hits / B.looks.clip(lower=1), [-1, 0, .1, 2], labels=['0', '<= 1 in 10', 'more']); B['seen for'] = pd.cut(B.looks, [-1, 9, 19, 1e6], labels=['< 10 looks', '10-19', '20 or more']); print('\nmemory: looks of the camera at the object x share recognised'); print(t(B, ['anchor', 'where', 'seen for', 'share']))
