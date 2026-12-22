#!/usr/bin/env python3
"""Paper tables from rescore_e4.py output, under both rules (before = e3, joint = e4), same definitions as the paper:
make_final_tables.pooled/verdict (merged level, summed counts, mean over reps) and the coda_state_table state metrics (full
level). usage: tables_e3_e4.py <rescore dir> [--json out.json]"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent)); import make_final_tables as M   # noqa: E402
B = Path(sys.argv[1]); D, PD = 'dynamic', 'potentially_dynamic'; OUT = {}
U = ['2_w1', '2_w2', '2_w3', '2_w4', '3_w1', '3_w2', '18_w1', '18_w2', '18_w3']; X = ['11_w1', '11_w2', '11_w3', '12_w1', '12_w2', '12_w3']
V = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']; JR = ['clark0', 'clark1', 'forbes', 'huangb', 'packard2', 'tressider2']
S3 = ['S2', 'S2r2', 'S2r3']; r3 = lambda p: [p, p + '2', p + '3']; cc = lambda W: ['coda' + ('0_' + w if w[0] == 'w' else w) for w in W]
TR = {'EMMC': ['EMMC'], 'EagerMOT': ['EM'], 'CP(CODa)+ST': ['ST'], 'DFM': ['DFM']}
UB = {**TR, 'CPZ10': ['CPZ10'], 'CPZ1': ['CPZ1'], 'Dynablox': r3('DBXF'), 'M-detector': r3('MDETF')}
LV = r3('LVDOTV3F')
FL = {'SINS': S3, 'Dynablox': r3('dynabloxF'), 'M-detector': r3('mdetectorF'), 'LV-DOT': r3('lvdotF'), 'Xu': r3('xuF'), 'Xu+YOLO': r3('xuyoloF'), 'CP(CODa)+ST': ['ST'],
      'EMMC': ['EMMC'], 'DFM': ['DFM'], 'EagerMOT': ['eagermota', 'eagermotb', 'eagermotc'], 'UniMT': ['unimta', 'unimtb', 'unimtc']}


def names(d, tag, W):
    """window names as the files of that directory spell them ('18_w1' or 'coda18_w1')"""
    p = B / 'before' / d
    return W if (p / f'{tag}_{W[0]}.json').exists() else [w[4:].removeprefix('0_') if w.startswith('coda') else w for w in W]


def table(name, rows):
    """rows: {method: (set/view, tags, windows)}; first row = SINS"""
    for rule in ('before', 'joint'):
        s = None
        for m, (d, tags, W) in rows.items():
            W = names(d, tags[0], W); p = B / rule / d; reps = M.pooled(str(p), tags, W)
            if len(reps) != len(tags): print(f'  MISSING {name} {rule} {m}: {len(reps)}/{len(tags)}'); continue
            for t, r in zip(tags, reps): r['idsw'] = sum(M.load(str(p), t, w)['idsw'] for w in W)
            o = {k: float(np.nanmean([r[k] for r in reps])) for k in ('mota', 'hota', 'idf1', 'recall', 'precision', 'idsw')}
            o.update(gt=int(sum(reps[0]['gt'])), reps=len(reps), mota_reps=[round(r['mota'], 2) for r in reps])
            if s is None: s = reps
            else: v = M.verdict(s, reps, W); o.update(wins=v['wins'], n=v['n'], p_sign=v['p_sign'], p_perm=v['p_perm'])
            OUT.setdefault(name, {}).setdefault(m, {})[rule] = o
    if name not in OUT: return
    print(f'\n== {name}: e3 -> e4   MOTA | HOTA | IDF1 | recall | precision | IDSW | SINS wins (sign p)')
    for m, v in OUT[name].items():
        a, b = v.get('before'), v.get('joint')
        if not a or not b: continue
        w = f"{a['wins']}/{a['n']} ({a['p_sign']}) -> {b['wins']}/{b['n']} ({b['p_sign']})" if 'wins' in a else ''
        print(f'  {m:12s} ' + ' | '.join(f'{a[k]:6.1f} ->{b[k]:6.1f}' for k in ('mota', 'hota', 'idf1', 'recall', 'precision')) + f" | {a['idsw']:.0f} -> {b['idsw']:.0f} | {w} | gt {a['gt']} {b['gt']}")


def states(name, rows):
    print(f'\n== {name}: e3 -> e4   D F1 | PD P | PD R | PD F1 | found % | false D/min')
    for m, (d, tags, W) in rows.items():
        W = names(d, tags[0], W)
        for rule in ('before', 'joint'):
            rr = []
            for t in tags:
                C, fpD, nf = {}, 0, 0
                for w in W:
                    f = B / rule / d / f'{t}_{w}.json'
                    if not f.exists(): print('  MISSING', name, rule, f.name); break
                    x = json.load(open(f))['metrics']['full']; fpD += x['fp_by_state'].get(D, 0); nf += x['num_frames']
                    for g, r in x['confusion'].items():
                        for p, n in r.items(): C[(g, p)] = C.get((g, p), 0) + n
                else:
                    o = {}
                    for s, k in ((D, 'D'), (PD, 'PD')):
                        tp = C.get((s, s), 0); row = sum(n for (g, _), n in C.items() if g == s); col = sum(n for (_, p), n in C.items() if p == s)
                        P, Rr = (tp / col if col else np.nan), tp / row; o[k + '_P'], o[k + '_R'] = 100 * P, 100 * Rr
                        o[k + '_F1'] = 200 * P * Rr / (P + Rr) if P + Rr > 0 else np.nan; o['gt_' + k] = row
                    o['found'] = 100 * (1 - C.get((PD, 'missed'), 0) / o['gt_PD']); o['falseD'] = (fpD + C.get((PD, D), 0)) / (nf / 600); rr.append(o)
            if rr: OUT.setdefault(name, {}).setdefault(m, {})[rule] = {k: float(np.mean([r[k] for r in rr])) for k in rr[0]}
        v = OUT.get(name, {}).get(m, {})
        if len(v) == 2: print(f'  {m:12s} ' + ' | '.join(f"{v['before'][k]:6.1f} ->{v['joint'][k]:6.1f}" for k in ('D_F1', 'PD_P', 'PD_R', 'PD_F1', 'found', 'falseD')) + f" | gt D {v['joint']['gt_D']:.0f} PD {v['joint']['gt_PD']:.0f}")


for v, n in (('e3', 'unseen, all frames'), ('e3/test', 'unseen, test frames'), ('pdprev', 'unseen, pdprev'), ('pdprev/test', 'unseen, pdprev test')):
    table(n, {'SINS': (f'unseen_sins/{v}', S3, U), **{m: (f'unseen_base/{v}', t, cc(U)) for m, t in UB.items()}, 'LV-DOT': (f'lvdot_v3/{v}', LV, cc(U))})
table('unseen, 360 deg (all360)', {'SINS': ('all360/.', S3, U), **{m: ('all360/.', t, cc(U)) for m, t in UB.items()}, 'LV-DOT': ('lvdot_v3/all360', LV, cc(U))})
OB = {**TR, 'Dynablox': ['DBX'], 'M-detector': ['MDET']}
for v, bv in (('e3', '.'), ('e3/test', 'test')):
    table(f'exposed 11/12 {v}', {'SINS': (f'old_sins/{v}', S3, X), **{m: (f'old_base/{bv}', t, X) for m, t in OB.items()}, 'LV-DOT': (f'lvdot_v3/{v}', LV, cc(X))})
    table(f'development {v}', {'SINS': (f'old_sins/{v}', S3 + ['S2r4', 'S2r5'], V), **{m: (f'old_base/{bv}', t, V) for m, t in OB.items()}, 'CPZ10': (f'old_cpz/{bv}', ['CPZ10'], V)})
states('states, unseen', {'SINS': ('unseen_sins/state', S3, U), **{m: ('unseen_base/state', t, cc(U)) for m, t in UB.items() if t[0] not in ('DBXF', 'MDETF')},
                          'Dynablox': ('unseen_dbxstate/.', r3('DBXF'), cc(U)), 'M-detector': ('unseen_dbxstate/.', r3('MDETF'), cc(U)), 'LV-DOT': ('lvdot_v3/state', LV, cc(U))})
states('states raw, unseen', {m: ('unseen_base/state_raw', t, cc(U)) for m, t in UB.items() if t[0] not in ('DBXF', 'MDETF')})
table('JRDB', {'SINS': ('jrdb_sins/e3', S3, JR), 'CP(CODa)+ST': ('jrdb_st/e3', ['ST'], JR), 'Dynablox': ('jrdb_base/.', r3('dynabloxF'), JR), 'M-detector': ('jrdb_base/.', r3('mdetectorF'), JR)}); states('JRDB states', {'SINS': ('jrdb_sins/state', S3, JR)})
for v in ('e3', 'pdprev'): table(f'ForeLab {v}', {m: (f'forelab/{v}', t, ['moving', 'steady']) for m, t in FL.items()})
states('ForeLab states', {m: ('forelab/state', t, ['moving', 'steady']) for m, t in FL.items()})
for v in ('trailing', 'buf0.7', 'buf1.2'): states(f'state sensitivity {v}, unseen', {'SINS': (f'causal/{v}', S3, U), **{m: (f'causal/{v}', t, cc(U)) for m, t in UB.items() if t[0] in ('EMMC', 'EM', 'ST', 'DFM', 'CPZ10')}})
for v in ('dyn0.2', 'dyn0.4'): states(f'GT threshold {v}, SINS unseen', {'SINS': (f'unseen_sins/{v}', S3, U)})
table('unseen e3ib (box ignored)', {'SINS': ('unseen_sins/e3ib', S3, U), **{m: ('unseen_base/e3ib', t, cc(U)) for m, t in UB.items() if t[0] not in ('DBXF', 'MDETF')}})
NB = {m: t for m, t in UB.items() if t[0] in ('EMMC', 'EM', 'ST', 'DFM', 'CPZ10')}
states('previously observable (pdprev), unseen', {'SINS': ('unseen_sins/pdprev', S3, U), **{m: ('unseen_base/pdprev', t, cc(U)) for m, t in NB.items()}})
states('previously observable, raw conversion, unseen', {m: ('pdprev_raw/.', t, cc(U)) for m, t in NB.items()})
print('\n== LV-DOT unseen, MOTA without identity switches (mean of reps)')
for rule in ('before', 'joint'):
    v = []
    for t in LV:
        ms = [M.load(str(B / rule / 'lvdot_v3/e3'), t, w) for w in cc(U)]; v.append(100 * (1 - sum(m['fp'] + m['fn'] for m in ms) / sum(m['num_gt'] for m in ms)))
    OUT.setdefault('LV-DOT without IDSW', {})[rule] = v; print(f'  {rule}: {np.mean(v):.1f}  {np.round(v, 2)}')
print('\n== SINS: GT still rows (state view) unmatched / PD / D [%]; precision of the D and PD labels [%]')
for n, d, tags, W in (('CODa unseen', 'unseen_sins/state', S3, U), ('JRDB', 'jrdb_sins/state', S3, JR)):
    for rule in ('before', 'joint'):
        q = []
        for t in tags:
            C = {}
            for w in W:
                for g, r in json.load(open(B / rule / d / f'{t}_{w}.json'))['metrics']['full']['confusion'].items():
                    for p, k in r.items(): C[(g, p)] = C.get((g, p), 0) + k
            row = [C.get((PD, x), 0) for x in ('missed', PD, D)]; pc = lambda s: 100 * C.get((s, s), 0) / sum(k for (g, p), k in C.items() if p == s)
            q.append([100 * x / sum(row) for x in row] + [pc(D), pc(PD)])
        q = np.mean(q, 0); OUT.setdefault('SINS still rows ' + n, {})[rule] = [float(x) for x in q]; print(f'  {n:12s} {rule:6s} {q.round(1)}')
print('\n== DFM recall by camera FOV (GT split by in_fov, e3 -> e4)')
for v in ('in', 'out', 'all'):
    q = []
    for rule in ('before', 'joint'):
        ms = [json.load(open(f))['metrics']['merged'] for f in sorted((B / rule / 'dfm_fov').glob(f'{v}_*.json'))]; tp = sum(m['tp'] for m in ms); gt = sum(m['num_gt'] for m in ms); q.append((100 * tp / gt, gt))
        OUT.setdefault('DFM FOV', {}).setdefault(v, {})[rule] = dict(recall=q[-1][0], gt=gt)
    print(f'  {v:4s} recall {q[0][0]:.1f} -> {q[1][0]:.1f}  gt {q[1][1]}')
if '--json' in sys.argv: json.dump(OUT, open(sys.argv[sys.argv.index('--json') + 1], 'w'), indent=1)
