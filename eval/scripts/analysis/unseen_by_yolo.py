#!/usr/bin/env python3
"""Missed agents inside an image that YOLO does not see, by annotated class (29/12), and the share of looks in which YOLO sees each still agent. usage: unseen_by_yolo.py <rows csv.gz of class_life.py> <windows dir>"""
import sys, pandas as pd
A = pd.read_csv(sys.argv[1], keep_default_na=False); C = {}
for w in A.w.unique():
    g = pd.read_csv(f'{sys.argv[2]}/coda{w}_gt.csv', keep_default_na=False); C.update({(w, int(i)): c for i, c in g[g['class'] != ''].groupby('track_id')['class'].first().items()})
A['cls'] = [C[w, int(i)] for w, i in zip(A.w, A.id)]; A['miss'] = A.missed.astype(str) == 'True'; A['img'] = A.imgs.astype(int) > 0; A['seen'] = A.ycls != ''; N = len(A)
M = A[A.miss & A.img & ~A.seen & ~A.link.str.startswith('a')]; T = M.groupby(['cls', 'state']).size().unstack(fill_value=0); T['points'] = (100 * T.sum(axis=1) / N).round(2); print('missed, in an image, not seen by YOLO, no other box on it:', len(M)); print(T.to_string())
I = A[A.img & (A.state != 'dynamic')]; print('\nstill agents in an image'); print(I.groupby('cls').agg(rows=('id', 'size'), agents=('id', lambda s: len(set(zip(I.loc[s.index, 'w'], s)))), seen=('seen', 'mean'), missed=('miss', 'mean'), range=('rng', lambda s: s.astype(float).median())).round(2).to_string())
