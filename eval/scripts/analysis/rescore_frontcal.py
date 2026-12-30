#!/usr/bin/env python3
"""Paper scores with the corrected front camera of CODa (30/12/2026). SRC = rescore_23dec_final (not touched), DST = new folder.
Windows of sequences 0, 10, 11, 12: every stored JSON is scored again with its own stored config (e4), only the paths change:
  ground truth -> corrected in_fov (derived/frontcal_root); SINS, ablation A D L M P S Z -> runs of sins_frontcal_30dec (selected.json);
  EMMC, EagerMOT, DeepFusionMOT -> baselines_frontcal_30dec/trackers/new; LV-DOT -> baselines_frontcal_30dec/lvdot.
  Methods that do not use that camera (CenterPoint, Dynablox, M-detector; ablation O = LiDAR only, T = stereo only) keep their outputs.
All other files are copied. control/ = runs of this PC with the old calibration, scored with the old ground truth (e3, all360).
Checks printed: LiDAR-only methods must give the same all360 counts as before.
usage: rescore_frontcal.py <src> <dst> [jobs] [--no-lvdot]"""
import json, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E   # noqa: E402
S, T = Path(sys.argv[1]).resolve() / 'joint', Path(sys.argv[2]).resolve(); NJ = int(sys.argv[3]) if len(sys.argv) > 3 else 8; NOLV = '--no-lvdot' in sys.argv
G, F, B = E.D / 'frontcal_root/derived/coda_windows', E.D / 'sins_frontcal_30dec', E.D / 'baselines_frontcal_30dec'; E.index(); jobs, src, wait = {}, {}, 0
NEWABL = 'ADLMPSZ'; TRK = ('EM', 'EMMC', 'DFM'); SAME = ('ST', 'DBX', 'MDET', 'CPZ10')


def sel(d):
    """run folder that counts: selected.json decides between the first run and its rerun"""
    assert (d / 'OK').exists(), d; s = d / 'selected.json'; use = json.load(open(s))['use'] if s.exists() else 'orig'
    d = d.with_name(d.name + '_rerun') if use == 'rerun' else d; r = [x for x in d.iterdir() if x.is_dir() and not x.name.endswith('_logs')]; assert len(r) == 1, r; return r[0]


def rep(t): return int(m.group(1)) if (m := re.search(r'r(\d)$', t)) else 1


for f in sorted(S.rglob('*.json')):
    r = f.relative_to(S); o = T / 'joint' / r; c = json.load(open(f)).get('config') or {}; m = re.match(r'coda((0|10|11|12)_w\d)_gt\.csv$', Path(c.get('gt', '')).name)
    if not m:
        if not o.exists(): o.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(f, o)
        continue
    w = m.group(1); k = w.removeprefix('0_'); top = r.parts[0]; tag = re.match(rf'(.+?)_(coda)?(?:{w}|{k})$', f.stem).group(1); c = dict(c)
    if isinstance(c.get('ignore_class'), list): c['ignore_class'], = c['ignore_class']   # stored as a list, given as one word (the Horse of 0_w2)
    assert (c.get('ignore_class') == 'Horse') == (w == '0_w2'), f
    if top == 'old_sins': c['run'] = sel(F / f'final/{k}_r{rep(tag)}')
    elif top == 'ablation' and r.parts[1] in NEWABL: c['run'] = sel(F / f'abl/{r.parts[1]}/{k}_r{rep(tag)}')
    elif top == 'ablation': assert r.parts[1] in 'OT'
    elif top == 'old_base' and tag in TRK: c['run'] = B / f'trackers/new/{tag}_{w}.csv'
    elif top == 'lvdot_v3':
        n = (re.search(r'F(\d?)$', tag).group(1) or '1'); c['run'] = B / f'lvdot/lvdotF{n}_coda{w}.bag'
        if not c['run'].exists():
            assert NOLV, c['run']; wait += 1; continue
    else: assert top in ('old_base', 'old_cpz') and tag in SAME, f
    if top == 'old_sins' and r.parts[1:-1] in (('e3',), ('all360',)) and k in ('w1', '10_w4', '12_w1') and rep(tag) <= 3: jobs[T / 'control' / r.parts[1] / f.name] = {**c, 'run': str(sel(F / f'control/{k}_r{rep(tag)}'))}
    c.update(run=str(c['run']), gt=str(G / f'coda{w}_gt.csv'), odom=str(G / f'coda{w}_odom'))
    if c.get('exclude_frames_of'): c['exclude_frames_of'] = c['gt']; assert w == '12_w1'
    jobs[o] = c; src[o] = f


def one(i):
    o, c = i
    if o.exists(): return 0
    o.parent.mkdir(parents=True, exist_ok=True); t = o.with_suffix('.tmp'); x = c.get('exclude_frames_of')
    q = E.command({k: v for k, v in c.items() if k != 'exclude_frames_of'}, 'joint', t) + (['--exclude-frames-of', E.fix(x)] if x else [])
    p = subprocess.run(q, capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', CODA_EVAL_CACHE=str(E.J / 'bags/rescore_cache')))
    if p.returncode: print('ERR', o, p.stderr[-300:], flush=True); return 1
    t.rename(o); return 0


print('jobs', len(jobs), 'LV-DOT files still to come', wait, flush=True)
with ThreadPoolExecutor(NJ) as ex: print('DONE errors', sum(ex.map(one, jobs.items())), flush=True)
bad = n = 0
for o, f in src.items():
    p = o.relative_to(T / 'joint').parts
    if 'all360' in p and (p[0] == 'old_cpz' or p[0] == 'old_base' and o.name.split('_')[0] in SAME or p[:2] == ('ablation', 'O')):
        a, b = (json.load(open(x))['metrics']['merged'] for x in (f, o)); n += 1; d = [k for k in ('fp', 'fn', 'idsw', 'num_gt', 'tp') if a[k] != b[k]]
        if d: bad += 1; print('CHANGED', '/'.join(p), {k: (a[k], b[k]) for k in d})
print(f'LiDAR-only all360 check: {n} files, {bad} changed')
