#!/usr/bin/env python3
"""K2 follow-up (laptop request 06/12): KITTI claims with SINS = the declared real-time profile (KRT, 3 reps) against every KITTI
baseline, with eval/scripts/analysis/bootstrap_claims.py and the options of final_v2/kitti_baselines/bootstrap_claims.txt
(--cluster window --mode full, n 10000, seed 0; the 21 seqs are the windows), at 40 / 25 / 20 m (e3, camera-only).
Baselines as in kitti_baselines (final_v2/kitti_baselines/{e3,e3_r25,e3_r20}): Dynablox K/K2/K3, M-detector K/K2/K3 with the Dell's
two complete reruns substituted (0001 rep K, 0004 rep K3: NAS derived/final_v2_dell_5dec/mdet_rerun, kitti_baselines/
mdetector_rerun_5dec.md), ST, EMMC, DFM (1 rep each). KRT: final_v2/kitti_rt/{e3,e3_r25,e3_r20}. Control: S2 vs M-detector with
the same substitution must reproduce the Dell's row statistics (+146.5 [+101.2, +219.3] at 40 m).
-> eval/results/final_v2/kitti_rt/bootstrap_claims_krt.{txt,json}"""
import json, os, re, subprocess, tempfile
from pathlib import Path
R = Path('eval/results/final_v2').resolve(); KB = R / 'kitti_baselines'; KR = R / 'kitti_rt'
MD = Path('/mnt/nas-imperatore/datasets_SINS/derived/final_v2_dell_5dec/mdet_rerun'); NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived')
SEQ = [f'{i:04d}' for i in range(21)]; PY = str(Path.home() / '.venvs/sins_eval/bin/python')
VIEW = {'40': 'e3', '25': 'e3_r25', '20': 'e3_r20'}
BASE = {'Dynablox': ['dynabloxK', 'dynabloxK2', 'dynabloxK3'], 'M-detector': ['mdetectorK', 'mdetectorK2', 'mdetectorK3'],
        'ST': ['ST'], 'EMMC': ['EMMC'], 'DFM': ['DFM']}
SUB = {('mdetectorK', '0001'): 'mdetectorK_rerun_0001.json', ('mdetectorK3', '0004'): 'mdetectorK3_rerun_0004.json'}
TMP = Path(tempfile.mkdtemp(prefix='krtc_', dir=os.environ.get('TMPDIR')))


def s2_src(rng, t, s):
    k = 1 if t == 'S2' else int(t[-1]); f = NAS / f'sins_final_v2/kitti/{s}_r{k}/selected.json'
    rr = f.exists() and json.load(open(f)).get('use') == 'rerun'
    if rng == '40': return R / 'kitti/e3' / f'{t}_{s}{"_rerun" if rr else ""}.json'
    return KB / VIEW[rng] / f'{t}{"_rerun" if rr else ""}_{s}.json'


def parse(txt):
    m = re.search(r'A (-?[\d.]+)\s+B (-?[\d.]+)\s+diff ([+-]?[\d.]+)', txt); ci = re.search(r'CI: \[([+-]?[\d.]+), ([+-]?[\d.]+)\]', txt)
    w = re.search(r'A better in (\d+)/(\d+), two-sided p ([\d.e-]+);\s+permutation test p ([\d.e-]+)', txt); v = re.search(r'verdict: (.+)', txt)
    return dict(sins=float(m[1]), baseline=float(m[2]), diff=float(m[3]), ci95=[float(ci[1]), float(ci[2])] if ci else None,
                sins_wins=int(w[1]), n=int(w[2]), p_sign=float(w[3]), p_perm=float(w[4]), verdict=v[1].strip())


out, txt = {}, []
for rng, view in VIEW.items():
    d = TMP / view; d.mkdir()
    for t in ('KRT', 'KRTr2', 'KRTr3'):
        for s in SEQ: os.symlink(KR / view / f'{t}_{s}.json', d / f'{t}_{s}.json')
    for t in ('S2', 'S2r2', 'S2r3'):
        for s in SEQ: os.symlink(s2_src(rng, t, s), d / f'{t}_{s}.json')
    for tags in BASE.values():
        for t in tags:
            for s in SEQ: os.symlink(MD / view / SUB[(t, s)] if (t, s) in SUB else KB / view / f'{t}_{s}.json', d / f'{t}_{s}.json')
    for a, name, b in [(['KRT', 'KRTr2', 'KRTr3'], n, tg) for n, tg in BASE.items()] + [(['S2', 'S2r2', 'S2r3'], 'M-detector (control, SINS = S2)', BASE['M-detector'])]:
        r = subprocess.run([PY, 'eval/scripts/analysis/bootstrap_claims.py', '--dir', str(d), '--a', *a, '--b', *b, '--windows', *SEQ,
                            '--cluster', 'window', '--mode', 'full', '--n', '10000', '--seed', '0'], capture_output=True, text=True)
        if r.returncode: print('FAIL', rng, name, r.stderr[-400:]); continue
        res = parse(r.stdout); out.setdefault(rng, {})[name] = res
        txt.append(f'== @{rng} SINS ({"/".join(a)}) vs {name} ({"/".join(b)})\n{r.stdout.strip()}')
        print(f"@{rng} {name:32s} SINS {res['sins']:7.1f} base {res['baseline']:8.1f} diff {res['diff']:+7.1f} CI {res['ci95']} wins {res['sins_wins']}/{res['n']} "
              f"p_sign {res['p_sign']:.2g} p_perm {res['p_perm']:.2g} -> {res['verdict']}", flush=True)
(KR / 'bootstrap_claims_krt.txt').write_text(__doc__ + '\n\n' + '\n'.join(txt) + '\n')
json.dump(dict(rule=__doc__, claims=out), open(KR / 'bootstrap_claims_krt.json', 'w'), indent=1)
