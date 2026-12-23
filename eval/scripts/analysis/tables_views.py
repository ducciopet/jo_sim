#!/usr/bin/env python3
"""Tables from rescore_views.py output (<dir>/joint): the three still-agent rules side by side (e3 = still agents outside the
camera view ignored, pdprev = scored when previously observable, all360 = every annotated agent), per split and method: MOTA,
HOTA, IDF1, recall, precision, IDSW (mean over reps), windows and sequences won by SINS (errors of the reps averaged, summed
over the windows of a sequence), per-window MOTA. States: F1 of matched pairs (as in the paper) and *_all, whose precision
denominator also has the unmatched predictions of that state (fp_by_state). Ablation: claims() of the paper.
usage: tables_views.py <dir> -> <dir>/tables_views.{json,txt}, ablation_views.json"""
import itertools, json, sys
from math import comb   # noqa: F401  (used by claims)
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent)); import make_final_tables as M, rescore_e4 as E   # noqa: E402
R = Path(sys.argv[1]).resolve(); B = R / 'joint'; OUT, TXT = {}, []; D, PD = 'dynamic', 'potentially_dynamic'
U = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); X = '11_w1 11_w2 11_w3 12_w1 12_w2 12_w3'.split(); V = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split()
JR = 'clark0 clark1 forbes huangb packard2 tressider2'.split(); FO = ['moving', 'steady']; r3 = lambda p: [p, p + '2', p + '3']; S3 = ['S2', 'S2r2', 'S2r3']; S5 = S3 + ['S2r4', 'S2r5']
seq = lambda w: w.split('_')[0] if '_w' in w else ('0' if w[0] == 'w' else w); say = lambda s: (TXT.append(s), print(s))
TR = {'EMMC': ['EMMC'], 'EagerMOT': ['EM'], 'CP(CODa)+ST': ['ST'], 'DFM': ['DFM']}; LV = r3('LVDOTV3F')
UB = {**TR, 'CPZ10': ['CPZ10'], 'CPZ1': ['CPZ1'], 'Dynablox': r3('DBXF'), 'M-detector': r3('MDETF')}; OB = {**TR, 'Dynablox': ['DBX'], 'M-detector': ['MDET']}
FL = {'SINS': S3, 'Dynablox': r3('dynabloxF'), 'M-detector': r3('mdetectorF'), 'LV-DOT': r3('lvdotF'), 'Xu': r3('xuF'), 'Xu+YOLO': r3('xuyoloF'), 'CP(CODa)+ST': ['ST'], 'EMMC': ['EMMC'], 'DFM': ['DFM'],
      'EagerMOT': ['eagermota', 'eagermotb', 'eagermotc'], 'UniMT': ['unimta', 'unimtb', 'unimtc']}
err = lambda m: m['fp'] + m['fn'] + m['idsw']
ub = lambda v: 'all360' if v == 'all360' else f'unseen_base/{v}'; us = lambda v: 'all360' if v == 'all360' else f'unseen_sins/{v}'; ob = lambda b, v: {'e3': b, 'e3/test': b + '/test'}.get(v, f'{b}/{v}')


def path(d, t, w):
    for n in (w, f'coda{w}' if '_' in w else f'coda0_{w}'):
        if (B / d / f'{t}_{n}.json').exists(): return B / d / f'{t}_{n}.json'
    raise FileNotFoundError(f'{d}/{t}_{w}')


J = {}
def met(d, t, w):
    f = path(d, t, w)
    if f not in J: j = json.load(open(f))['metrics']; J[f] = dict(merged=j['merged'], full={k: j['full'][k] for k in ('confusion', 'fp_by_state', 'num_frames')})
    return J[f]


def table(name, rows, W):
    s = None; say(f'\n== {name}: MOTA | HOTA | IDF1 | recall | precision | IDSW | gt | windows won by SINS | sequences won (per sequence SINS/method)')
    for m, (d, tags) in rows.items():
        try: ms = [[met(d, t, w)['merged'] for w in W] for t in tags]
        except FileNotFoundError as e: say(f'  {m:12s} MISSING {e}'); continue
        reps = []
        for q in ms:
            gt, fp, fn, tp = (sum(x[k] for x in q) for k in ('num_gt', 'fp', 'fn', 'tp')); h = {k: list(np.sum([x['hota_alpha'][k] for x in q], axis=0)) for k in ('tp', 'fn', 'fp', 'assa_num')}
            reps.append(dict(mota=100 * (1 - sum(map(err, q)) / gt), hota=100 * M.hota_from_sums(h)[0], idf1=200 * sum(x['idtp'] for x in q) / (gt + sum(x['num_pred'] for x in q)), recall=100 * tp / gt, precision=100 * tp / max(1, tp + fp), idsw=sum(x['idsw'] for x in q)))
        o = {k: float(np.mean([r[k] for r in reps])) for k in reps[0]}; e = np.mean([[err(x) for x in q] for q in ms], 0); g = np.array([x['num_gt'] for x in ms[0]], float)
        Q = list(dict.fromkeys(map(seq, W))); I = {q: [i for i, w in enumerate(W) if seq(w) == q] for q in Q}
        o.update(gt=int(g.sum()), frames=int(sum(x['num_frames'] for x in ms[0])), reps=len(tags), mota_reps=[r['mota'] for r in reps], per_window={w: (100 * (1 - a / b) if b else None) for w, a, b in zip(W, e, g)}, per_sequence={q: 100 * (1 - e[i].sum() / g[i].sum()) for q, i in I.items()}); x = ''
        if s is None: s = (e, o)
        else: o.update(wins=int((s[0] < e).sum()), ties=int((s[0] == e).sum()), n=len(W), seq_wins=sum(s[1]['per_sequence'][q] > o['per_sequence'][q] for q in Q), n_seq=len(Q)); x = f"{o['wins']}/{o['n']} | {o['seq_wins']}/{o['n_seq']} (" + ', '.join(f"{q}: {s[1]['per_sequence'][q]:.1f}/{o['per_sequence'][q]:.1f}" for q in Q) + ')'
        OUT.setdefault(name, {})[m] = o; say(f"  {m:12s} {o['mota']:6.1f} | {o['hota']:5.1f} | {o['idf1']:5.1f} | {o['recall']:5.1f} | {o['precision']:5.1f} | {o['idsw']:6.0f} | {o['gt']} | {x}")


def st(ms):
    C, fp, nf = {}, {}, 0
    for m in ms:
        nf += m['num_frames']
        for k, n in m['fp_by_state'].items(): fp[k] = fp.get(k, 0) + n
        for g, r in m['confusion'].items():
            for p, n in r.items(): C[g, p] = C.get((g, p), 0) + n
    o = {}
    for s, k in ((D, 'D'), (PD, 'PD')):
        tp = C.get((s, s), 0); row = sum(n for (g, _), n in C.items() if g == s); col = sum(n for (_, p), n in C.items() if p == s); o[k + '_R'] = 100 * tp / row if row else np.nan; o['gt_' + k] = row
        for x, c in (('', col), ('_all', col + fp.get(s, 0))): P = 100 * tp / c if c else np.nan; o[k + '_P' + x] = P; o[k + '_F1' + x] = 2 * P * o[k + '_R'] / (P + o[k + '_R']) if P + o[k + '_R'] > 0 else np.nan
    o['found'] = 100 * (1 - C.get((PD, 'missed'), 0) / o['gt_PD']) if o['gt_PD'] else np.nan; o['falseD_min'] = (fp.get(D, 0) + C.get((PD, D), 0)) / (nf / 600); return o


def states(name, rows, W):
    say(f'\n== {name}: D F1 (matched -> all predictions) | PD P | PD R | PD F1 | found | false D/min | gt D, PD')
    for m, (d, tags) in rows.items():
        try: r = [st([met(d, t, w)['full'] for w in W]) for t in tags]
        except FileNotFoundError as e: say(f'  {m:12s} MISSING {e}'); continue
        o = OUT.setdefault(name, {})[m] = {k: float(np.mean([x[k] for x in r])) for k in r[0]}
        say(f"  {m:12s} {o['D_F1']:5.1f} -> {o['D_F1_all']:5.1f} | {o['PD_P']:5.1f} -> {o['PD_P_all']:5.1f} | {o['PD_R']:5.1f} | {o['PD_F1']:5.1f} -> {o['PD_F1_all']:5.1f} | {o['found']:5.1f} | {o['falseD_min']:5.0f} | {o['gt_D']:.0f} {o['gt_PD']:.0f}")


for t in ('', '/test'):
    for v in ('e3', 'pdprev', 'all360'):
        lab = f"{v}, {'official testing frames' if t else 'all frames'}"; u = lambda b: (ub if b else us)(v) + t
        table(f'CODa unseen, {lab}', {'SINS': (u(0), S3), **{m: (('unseen_base/all360' if v == 'all360' else f'unseen_base/{v}') + t, x) for m, x in UB.items()}, 'LV-DOT': (f'lvdot_v3/{v}{t}', LV)} if v != 'all360' else
              {'SINS': (f'unseen_sins/all360{t}', S3), **{m: (f'unseen_base/all360{t}', x) for m, x in UB.items()}, 'LV-DOT': (f'lvdot_v3/all360{t}', LV)}, U)
        table(f'CODa exposed 11/12, {lab}', {'SINS': (f'old_sins/{v}{t}', S3), **{m: (ob('old_base', v + t), x) for m, x in OB.items()}, 'LV-DOT': (f'lvdot_v3/{v}{t}', LV)}, X)
        table(f'CODa development, {lab}', {'SINS': (f'old_sins/{v}{t}', S5), **{m: (ob('old_base', v + t), x) for m, x in OB.items()}, 'CPZ10': (ob('old_cpz', v + t), ['CPZ10'])}, V)
for v in ('e3', 'pdprev', 'all360'):
    table(f'JRDB, {v}', {'SINS': (f'jrdb_sins/{v}', S3), 'CP(CODa)+ST': (f'jrdb_st/{v}', ['ST']), **{m: (ob('jrdb_base', v), r3(p)) for m, p in (('Dynablox', 'dynabloxF'), ('M-detector', 'mdetectorF'))}}, JR)
    table(f'ForeLab, {v}', {m: (f'forelab/{v}', t) for m, t in FL.items()}, FO)
for s in ('state', 'state360'):
    x = 'unseen_dbxstate/state360' if s == 'state360' else 'unseen_dbxstate'
    states(f'states CODa unseen, {s}', {'SINS': (f'unseen_sins/{s}', S3), **{m: (f'unseen_base/{s}', t) for m, t in UB.items() if t[0] not in ('DBXF', 'MDETF')}, 'Dynablox': (x, r3('DBXF')), 'M-detector': (x, r3('MDETF')), 'LV-DOT': (f'lvdot_v3/{s}', LV)}, U)
    states(f'states JRDB, {s}', {'SINS': (f'jrdb_sins/{s}', S3)}, JR); states(f'states ForeLab, {s}', {m: (f'forelab/{s}', t) for m, t in FL.items()}, FO)
NB = {m: UB[m] for m in ('EMMC', 'EagerMOT', 'CP(CODa)+ST', 'DFM', 'CPZ10')}
for v in ('trailing', 'buf0.7', 'buf1.2'): states(f'state sensitivity {v}, unseen', {'SINS': (f'causal/{v}', S3), **{m: (f'causal/{v}', t) for m, t in NB.items()}}, U)
for v in ('dyn0.2', 'dyn0.4'): states(f'GT threshold {v}, SINS unseen', {'SINS': (f'unseen_sins/{v}', S3)}, U)
states('raw conversion, unseen', {m: ('unseen_base/state_raw', t) for m, t in UB.items() if t[0] not in ('DBXF', 'MDETF')}, U)
states('previously observable, unseen', {'SINS': ('unseen_sins/pdprev', S3), **{m: ('unseen_base/pdprev', t) for m, t in NB.items()}}, U)
states('previously observable, raw conversion, unseen', {m: ('pdprev_raw', t) for m, t in NB.items()}, U)
table('CODa unseen, e3ib (box ignored)', {'SINS': ('unseen_sins/e3ib', S3), **{m: ('unseen_base/e3ib', t) for m, t in UB.items() if t[0] not in ('DBXF', 'MDETF')}}, U)
q = [100 * (1 - sum(m['fp'] + m['fn'] for m in x) / sum(m['num_gt'] for m in x)) for x in ([met('lvdot_v3/e3', t, w)['merged'] for w in U] for t in LV)]; OUT['LV-DOT without IDSW, unseen e3'] = q; say(f'\n== LV-DOT unseen e3 without identity switches: {np.mean(q):.1f}')
say('\n== DFM recall by camera FOV, unseen')
for v in ('in', 'out', 'all'):
    ms = [json.load(open(f))['metrics']['merged'] for f in sorted((B / 'dfm_fov').glob(f'{v}_*.json'))]; tp, gt = sum(m['tp'] for m in ms), sum(m['num_gt'] for m in ms); OUT.setdefault('DFM FOV', {})[v] = dict(recall=100 * tp / gt, gt=gt, n=len(ms)); say(f'  {v:4s} recall {100 * tp / gt:.1f}  gt {gt}  files {len(ms)}')
say('\n== SINS still GT rows (state view) unmatched / PD / D [%], precision of the D and PD labels, matched predictions')
for n, d, W in (('CODa unseen', 'unseen_sins/state', U), ('JRDB', 'jrdb_sins/state', JR)):
    q = []
    for t in S3:
        C = {}
        for w in W:
            for g, r in met(d, t, w)['full']['confusion'].items():
                for p, k in r.items(): C[g, p] = C.get((g, p), 0) + k
        row = [C.get((PD, x), 0) for x in ('missed', PD, D)]; pc = lambda s: 100 * C.get((s, s), 0) / sum(k for (g, p), k in C.items() if p == s); q.append([100 * x / sum(row) for x in row] + [pc(D), pc(PD)])
    OUT['SINS still rows ' + n] = [float(x) for x in np.mean(q, 0)]; say(f'  {n:12s} {np.mean(q, 0).round(1)}')
src = open(E.D / 'sins_ablation_v2/scores/ablation_v2_score.py').read(); exec(src[src.index('def claims('):src.index('def coda_err(')]); ABL = {}
for v in ('e3', 'pdprev', 'all360'):
    say(f'\n== ablation, {v}: arm split diff [CI] windows p_sign p_perm | arm S2 false/min')
    for a in 'PSLDAMOZT':
        for sp, W in ((('seq0_10', V[:8]),) if a in 'ZT' else (('all', V + U), ('dev', V), ('unseen', U))):
            f = lambda k, w, arm: met((f'ablation/{a}/' + ('coda_new' if w in U else 'coda') if arm else ('unseen_sins' if w in U else 'old_sins')) + f'/{v}', ('A2' + a if arm else 'S2') + ('' if k == 1 else f'r{k}'), w)['merged']
            e = [np.mean([[err(f(k, w, z)) for w in W] for k in (1, 2, 3)], 0) for z in (1, 0)]; g = np.array([f(1, w, 0)['num_gt'] for w in W], float); c = claims(e[0], e[1], g, W)
            for n, z in (('arm_false_min', 1), ('s2_false_min', 0)): c[n] = float(np.mean([sum(f(k, w, z)['fp'] for w in W) / (sum(f(k, w, z)['num_frames'] for w in W) / 600) for k in (1, 2, 3)]))
            c['per_window'] = {w: [100 * (1 - x / y) for x in (p, q)] for w, p, q, y in zip(W, *e, g)}; ABL.setdefault(v, {}).setdefault(a, {})[sp] = c
            say(f"  {a} {sp:7s} {c['diff']:+6.2f} {[round(x, 2) for x in c['ci95']] if c['ci95'] else '-'} {c['arm_better_windows']}/{c['nonzero_windows']} {c['p_sign']:.3f} {c['p_perm']:.4f} | {c['arm']:.1f} {c['s2']:.1f} {c['arm_false_min']:.0f}/{c['s2_false_min']:.0f}")
json.dump(OUT, open(R / 'tables_views.json', 'w'), indent=1, default=float); json.dump(ABL, open(R / 'ablation_views.json', 'w'), indent=1, default=float); (R / 'tables_views.txt').write_text('\n'.join(TXT) + '\n')
