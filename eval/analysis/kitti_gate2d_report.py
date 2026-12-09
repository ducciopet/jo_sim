#!/usr/bin/env python3
"""V5 report (9/12, Dell): aggregates eval/results/dev/kitti_gate2d/per_run.json (kitti_gate2d.py) into summary.json + REPORT.md.
Pooled e3 MOTA per rep = 100 * (1 - (FP + FN + IDSW) / num_gt) summed over the 21 sequences ('full' and 'merged' levels), mean of the 3 reps;
precision = TP/(TP+FP), recall = TP/num_gt. Per-seq MOTA delta = per-seq MOTA (mean over reps) of the variant minus the ungated control.
TrackEval (--trackeval): car/pedestrian HOTA/MOTA from the Phase A setup (score_kitti_dir.sh, TrackEval Kitti2DBox) on the txt/<variant>/r<k>/ files.
usage: kitti_gate2d_report.py [--dir eval/results/dev/kitti_gate2d] [--trackeval]"""
import argparse, json, subprocess, re
from pathlib import Path
import numpy as np

SEQ = [f'{i:04d}' for i in range(21)]
SCORE = '/mnt/konstanz/datasets_SINS/derived/baselines_ext/work/simpletrack_kitti_adapter/score_kitti_dir.sh'   # Phase A TrackEval wrapper, unchanged (TrackEval bundled with DeepFusionMOT, sins_em env); needs ABSOLUTE paths
VN = {'none': 'ungated (control)', 'A3': 'gate A: current + previous 3 frames', 'A0': 'gate B: current frame only (informational)'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default='eval/results/dev/kitti_gate2d')
    ap.add_argument('--trackeval', action='store_true')
    a = ap.parse_args()
    D = Path(a.dir); R = json.load(open(D / 'per_run.json'))
    S = {}; L = ['# V5: offline 2D-confirmation publication gate on the KITTI KRT runs (Dell, 9/12)', '',
                 'Existing runs only (KRT, 3 reps x 21 seq), yolo2d_kitti boxes, rule fixed before looking (see eval/analysis/kitti_gate2d.py). '
                 'Pooled over the 21 sequences per rep, mean (min..max) of the 3 reps.', '']
    for lvl in ('full', 'merged'):
        L += [f'## 1) e3 pooled, level {lvl}', '', '| range | variant | MOTA | FP | FN | IDSW | precision | recall | per rep MOTA |', '|---|---|---|---|---|---|---|---|---|']
        for rng in (40, 25, 20):
            for v in ('none', 'A3', 'A0'):
                reps = []
                for k in (1, 2, 3):
                    m = [R[f'{s}_r{k}']['metrics'][f'{rng}|{v}'][lvl] for s in SEQ]
                    g = sum(x['num_gt'] for x in m); tp = sum(x['tp'] for x in m); fp = sum(x['fp'] for x in m); fn = sum(x['fn'] for x in m); ids = sum(x['idsw'] for x in m)
                    reps.append(dict(mota=100 * (1 - (fp + fn + ids) / g), fp=fp, fn=fn, idsw=ids, prec=100 * tp / max(1, tp + fp), rec=100 * tp / g))
                mm = {q: float(np.mean([r[q] for r in reps])) for q in reps[0]}
                S[f'{lvl}|{rng}|{v}'] = dict(mean=mm, reps=reps)
                L.append(f"| {rng} m | {VN[v]} | {mm['mota']:.1f} ({min(r['mota'] for r in reps):.1f}..{max(r['mota'] for r in reps):.1f}) | {mm['fp']:.0f} | {mm['fn']:.0f} | {mm['idsw']:.0f} | "
                         f"{mm['prec']:.1f} | {mm['rec']:.1f} | " + ' / '.join(f"{r['mota']:.1f}" for r in reps) + ' |')
        L.append('')
        L.append(f'Delta MOTA vs control ({lvl}): ' + '; '.join(f"{rng} m A {S[f'{lvl}|{rng}|A3']['mean']['mota'] - S[f'{lvl}|{rng}|none']['mean']['mota']:+.2f} / B {S[f'{lvl}|{rng}|A0']['mean']['mota'] - S[f'{lvl}|{rng}|none']['mean']['mota']:+.2f}" for rng in (40, 25, 20)))
        L.append('')
    # per-seq delta at 40 m (full)
    L += ['## 1b) per-sequence MOTA at 40 m (mean over 3 reps, full level): control, gate A (delta), gate B (delta)', '', '| seq | control | A | delta A | B | delta B |', '|---|---|---|---|---|---|']
    ps = {}
    for s in SEQ:
        row = {}
        for v in ('none', 'A3', 'A0'):
            row[v] = float(np.mean([100 * R[f'{s}_r{k}']['metrics'][f'40|{v}']['full']['mota'] for k in (1, 2, 3)]))
        ps[s] = row
        L.append(f"| {s} | {row['none']:.1f} | {row['A3']:.1f} | {row['A3'] - row['none']:+.1f} | {row['A0']:.1f} | {row['A0'] - row['none']:+.1f} |")
    S['per_seq_mota_40_full'] = ps
    L.append(f"\nSequences improved by gate A: {sum(ps[s]['A3'] > ps[s]['none'] for s in SEQ)}/21, worsened {sum(ps[s]['A3'] < ps[s]['none'] for s in SEQ)}/21; "
             f"gate B improved {sum(ps[s]['A0'] > ps[s]['none'] for s in SEQ)}/21, worsened {sum(ps[s]['A0'] < ps[s]['none'] for s in SEQ)}/21.\n")
    # rows at 40 m
    T = {}
    for s in SEQ:
        for k in (1, 2, 3):
            for q, v in R[f'{s}_r{k}']['rows40'].items():
                T[q] = T.get(q, 0) + v
    S['rows40'] = T
    n_rep = 3
    L += ['## 3) dropped rows at 40 m (e3 row sampling, 21 seq x 3 reps pooled; per rep = /3)', '',
          f"TP rows {T['tp']} (in reliable FOV {T['tp_rel']}), FP rows {T['fp']} (in reliable FOV {T['fp_rel']}).", '',
          '| variant | dropped TP | dropped FP | FP dropped by type: never / displaced / left / duplicate / agent_not_scored |', '|---|---|---|---|']
    for v, key in (('A (current + 3 prev)', 'A3'), ('B (current only)', 'A0')):
        L.append(f"| {v} | {T['tp_drop_' + key]} ({100 * T['tp_drop_' + key] / T['tp']:.2f}% of TP) | {T['fp_drop_' + key]} ({100 * T['fp_drop_' + key] / T['fp']:.1f}% of FP) | " +
                 ' / '.join(f"{T.get(f'fp_{t}_drop_{key}', 0)} of {T.get(f'fp_{t}', 0)}" for t in ('never', 'displaced', 'left', 'duplicate', 'agent_not_scored')) + ' |')
    L += ['', '## 4) share of e3 FP rows in the reliable FOV (upper bound of what this gate can touch)', '',
          f"FP rows in the reliable FOV: {T['fp_rel']} of {T['fp']} = {100 * T['fp_rel'] / T['fp']:.1f}%; by type: " +
          '; '.join(f"{t} {T.get(f'fp_{t}_rel', 0)}/{T.get(f'fp_{t}', 0)} ({100 * T.get(f'fp_{t}_rel', 0) / max(1, T.get(f'fp_{t}', 0)):.0f}%)" for t in ('never', 'displaced', 'left', 'duplicate', 'agent_not_scored')) + '.',
          f"TP rows in the reliable FOV: {T['tp_rel']} of {T['tp']} = {100 * T['tp_rel'] / T['tp']:.1f}%.", '']
    if a.trackeval:
        TE = {}
        L += ['## 2) TrackEval (Kitti2DBox, Car / Pedestrian, 21 seq; Phase A setup via score_kitti_dir.sh)', '', '| variant | rep | car HOTA | car MOTA | ped HOTA | ped MOTA |', '|---|---|---|---|---|---|']
        for v in ('none', 'A3', 'A0'):
            for k in (1, 2, 3):
                out = subprocess.run(['bash', SCORE, str((D / 'txt' / v / f'r{k}').resolve()), str((D / 'te' / v / f'r{k}').resolve())], capture_output=True, text=True).stdout
                d = {}
                for line in out.strip().split('\n'):
                    mt = re.match(r'(\w+)\s+HOTA ([\d.]+) DetA ([\d.]+) AssA ([\d.]+) \| MOTA ([-\d.]+)', line)
                    if mt:
                        d[mt.group(1)] = dict(HOTA=float(mt.group(2)), DetA=float(mt.group(3)), AssA=float(mt.group(4)), MOTA=float(mt.group(5)))
                TE[f'{v}|r{k}'] = d
                L.append(f"| {VN[v]} | r{k} | {d.get('car', {}).get('HOTA')} | {d.get('car', {}).get('MOTA')} | {d.get('pedestrian', {}).get('HOTA')} | {d.get('pedestrian', {}).get('MOTA')} |")
        for v in ('none', 'A3', 'A0'):
            for c in ('car', 'pedestrian'):
                for q in ('HOTA', 'MOTA'):
                    vals = [TE[f'{v}|r{k}'].get(c, {}).get(q) for k in (1, 2, 3)]
                    if all(x is not None for x in vals):
                        TE[f'{v}|mean|{c}|{q}'] = float(np.mean(vals))
        S['trackeval'] = TE
        L += ['', 'Means: ' + '; '.join(f"{VN[v]}: car HOTA {TE.get(f'{v}|mean|car|HOTA', float('nan')):.1f} MOTA {TE.get(f'{v}|mean|car|MOTA', float('nan')):.1f}, ped HOTA {TE.get(f'{v}|mean|pedestrian|HOTA', float('nan')):.1f} MOTA {TE.get(f'{v}|mean|pedestrian|MOTA', float('nan')):.1f}" for v in ('none', 'A3', 'A0')), '']
    json.dump(S, open(D / 'summary.json', 'w'), indent=1)
    (D / 'REPORT.md').write_text('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
