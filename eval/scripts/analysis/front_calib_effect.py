#!/usr/bin/env python3
"""Effect of the corrected front calibration: coda_v22cr with it (SB, smallbox36_aw) against the same code and profile with CODa's file (CR, classrec36_aw, same day); the 10 windows without front camera are the control. usage: front_calib_effect.py"""
import json; P = 'eval/results/dev/'; F = lambda a, w, v: json.load(open(P + ('smallbox36_aw/' if a == 'SB' else 'classrec36_aw/') + f'{v}_{a}_{w}.json'))['metrics']
G = {'front camera (8 dev)': '0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5', 'control (16_w1 + unseen)': '16_w1 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'}
for g, W in G.items():
    for k in F('SB', '0_w1', 'e4'):
        t = {}; L = []
        for w in W.split():
            m = {a: F(a, w, 'e4')[k] for a in ('CR', 'SB')}; q = {a: [m[a].get(x, 0) for x in ('fp', 'fn', 'idsw', 'num_gt')] for a in m}; L.append(f'{w} {sum(q["CR"][:3])}->{sum(q["SB"][:3])}')
            for a in q: t[a] = [x + y for x, y in zip(t.get(a, [0] * 4), q[a])]
        e = {a: sum(v[:3]) for a, v in t.items()}; print(f'{g:25s} {k:12s} errors {e["CR"]} -> {e["SB"]} | MOTA {100 * (1 - e["CR"] / max(1, t["CR"][3])):.1f} -> {100 * (1 - e["SB"] / max(1, t["SB"][3])):.1f} | fp fn idsw {t["CR"][:3]} -> {t["SB"][:3]} || ' + ', '.join(L))
