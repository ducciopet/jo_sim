#!/usr/bin/env python3
"""K2 / U3 (06/12): every SINS KITTI number from the declared real-time profile kitti_tracking_v2pbjgft (tag KRT, 3 reps,
chain_krt.sh, NAS sins_final_v2/kitti_rt), next to paper-v2 S2 (kitti_tracking_v2, 3 reps). Pure analysis of the recorded runs.
  1. e3 (camera-only, --ignore-undefined) at 40 m (run_final's own scoring, final_v2/kitti_rt/e3), 25 m and 20 m (scored here, as
     kitti_baselines_score.py: final_v2/kitti_rt/e3_r25, e3_r20; S2 from final_v2/kitti_baselines/e3_r25, e3_r20), state
     (--state-buffer 0.5) and pdprev (--pd-prev-observable) at 40 m. Pooled with make_final_tables.py's pooled() and verdict()
     (level 'merged', reps mean and range, exact sign + permutation over the 21 seqs, seq bootstrap since >= 10). Also MOTA at
     level 'full' (every output counted, as the KITTI baseline table).
  2. official TrackEval (trackeval_kitti.py, Kitti2DBox, Car + Pedestrian) on the sins_to_kitti files of KRT, KRTr2, KRTr3.
  3. velocity (eval/analysis/velocity_eval.py, e3 view: 40 m, --camera-only, --cam-json) pooled over the 3 reps.
Reruns: the run named by <seq>_r<k>/selected.json (none was flagged for KRT).
-> eval/results/final_v2/kitti_rt/krt_summary.json, trackeval_official_krt.json; final_v2/velocity/kitti_SINS_KRT_pooled.json"""
import json, os, subprocess, sys, tempfile
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
sys.path.insert(0, 'eval/scripts/analysis')
from make_final_tables import pooled, verdict   # noqa: E402
N = Path('/mnt/nas-imperatore/datasets_SINS/derived'); IN = N / 'final_inputs/kitti'; K = Path('/mnt/nas-imperatore/datasets_SINS/KITTI_tracking/training')
R = Path('eval/results/final_v2').resolve(); O = R / 'kitti_rt'; PY = str(Path.home() / '.venvs/sins_eval/bin/python')
SEQ = [f'{i:04d}' for i in range(21)]; TMP = Path(tempfile.mkdtemp(prefix='krt_', dir=os.environ.get('TMPDIR')))


def run_of(base, ds, tag, s, k):
    """(dir of the selected run, rerun?)"""
    f = N / f'{ds}/{s}_r{k}/selected.json'; rr = f.exists() and json.load(open(f)).get('use') == 'rerun'
    t = tag if k == 1 else f'{tag}r{k}'
    return N / f'{ds}/{s}_r{k}{"_rerun" if rr else ""}/{t}_v2_kitti_{s}', rr


KT = [('KRT' if k == 1 else f'KRTr{k}', k) for k in (1, 2, 3)]; ST = [('S2' if k == 1 else f'S2r{k}', k) for k in (1, 2, 3)]


def score(j):
    t, s, rng, sub = j; run, _ = run_of(None, 'sins_final_v2/kitti_rt', 'KRT', s, dict(KT)[t]); o = O / sub / f'{t}_{s}.json'
    if o.exists(): return
    o.parent.mkdir(parents=True, exist_ok=True)
    r = subprocess.run([PY, 'eval/coda_eval.py', '--ignore-undefined', '--method', 'sins', '--run', str(run), '--gt', str(IN / f'{s}_gt.csv'),
                        '--odom', str(IN / f'{s}_odom'), '--camera-only', '--cam-json', str(IN / f'{s}_cam.json'), '--range', rng, '--out', str(o)],
                       capture_output=True, text=True)
    if r.returncode: print('FAIL', t, s, rng, r.stderr[-300:], flush=True)


with ThreadPoolExecutor(6) as ex:
    list(ex.map(score, [(t, s, rng, sub) for t, _ in KT for s in SEQ for rng, sub in (('25', 'e3_r25'), ('20', 'e3_r20'))]))


def src(view, t, k, s, krt):
    """path of the JSON of rep tag t (rep k) on seq s for view."""
    ds = 'sins_final_v2/kitti_rt' if krt else 'sins_final_v2/kitti'
    _, rr = run_of(None, ds, t, s, k)
    if krt: return O / view / f'{t}_{s}{"_rerun" if rr else ""}.json'
    if view in ('e3', 'state', 'pdprev'): return R / 'kitti' / view / f'{t}_{s}{"_rerun" if rr else ""}.json'
    return R / 'kitti_baselines' / view / f'{t}{"_rerun" if rr else ""}_{s}.json'


def full_mota(paths):
    M = [json.load(open(p))['metrics']['full'] for p in paths]; g = sum(m['num_gt'] for m in M)
    return 100 * (1 - sum(m['fp'] + m['fn'] + m['idsw'] for m in M) / g)


out = dict(rule=__doc__, views={})
for view in ('e3', 'e3_r25', 'e3_r20', 'state', 'pdprev'):
    d = TMP / view; d.mkdir(parents=True)
    for tags, krt in ((KT, True), (ST, False)):
        for t, k in tags:
            for s in SEQ: os.symlink(src(view, t, k, s, krt), d / f'{t}_{s}.json')
    a, b = pooled(d, [t for t, _ in KT], SEQ), pooled(d, [t for t, _ in ST], SEQ)
    m = lambda r, key: dict(mean=float(np.nanmean([q[key] for q in r])), min=float(np.nanmin([q[key] for q in r])), max=float(np.nanmax([q[key] for q in r])))
    keys = ('mota', 'idf1', 'hota', 'deta', 'assa', 'recall', 'precision', 'f1d', 'f1pd')
    out['views'][view] = dict(KRT={k: m(a, k) for k in keys}, S2={k: m(b, k) for k in keys}, verdict_KRT_vs_S2=verdict(a, b, SEQ),
                              full_mota=dict(KRT=[full_mota([d / f'{t}_{s}.json' for s in SEQ]) for t, _ in KT],
                                             S2=[full_mota([d / f'{t}_{s}.json' for s in SEQ]) for t, _ in ST]),
                              idsw=dict(KRT=[sum(json.load(open(d / f'{t}_{s}.json'))['metrics']['merged']['idsw'] for s in SEQ) for t, _ in KT],
                                        S2=[sum(json.load(open(d / f'{t}_{s}.json'))['metrics']['merged']['idsw'] for s in SEQ) for t, _ in ST]))
    v = out['views'][view]; vv = v['verdict_KRT_vs_S2']
    print(f"{view:7s} MOTA KRT {v['KRT']['mota']['mean']:6.1f} ({v['KRT']['mota']['min']:.1f}-{v['KRT']['mota']['max']:.1f})  S2 {v['S2']['mota']['mean']:6.1f} | "
          f"HOTA {v['KRT']['hota']['mean']:5.1f} / {v['S2']['hota']['mean']:5.1f} | IDF1 {v['KRT']['idf1']['mean']:5.1f} / {v['S2']['idf1']['mean']:5.1f} | "
          f"F1 D {v['KRT']['f1d']['mean']:5.1f}/{v['S2']['f1d']['mean']:5.1f} PD {v['KRT']['f1pd']['mean']:5.1f}/{v['S2']['f1pd']['mean']:5.1f} | "
          f"full MOTA {np.mean(v['full_mota']['KRT']):6.1f} / {np.mean(v['full_mota']['S2']):6.1f} | {vv['verdict']} {vv['wins']}/{vv['n']} CI {vv['ci']}", flush=True)

# latency / drops from the manifests
lat = []
for t, k in KT:
    for s in SEQ:
        mf = json.load(open(N / f'sins_final_v2/kitti_rt/{s}_r{k}/manifest.json'))
        lat.append(dict(seq=s, rep=k, gate=mf['load_gate'], median=mf['latency_ms']['median'], p90=mf['latency_ms']['p90'], drops=max(mf['dropped_pct'].values())))
out['latency'] = dict(runs=lat, median_of_medians=float(np.median([x['median'] for x in lat])), p90_max=max(x['p90'] for x in lat),
                      runs_p90_over_100=sum(x['p90'] > 100 for x in lat), max_drops=max(x['drops'] for x in lat), gates=sorted({x['gate'] for x in lat}))
print('latency', {k: v for k, v in out['latency'].items() if k != 'runs'}, flush=True)

# official TrackEval
root = TMP / 'te'; g = root / 'gt/kitti/kitti_2d_box_train'; (g / 'label_02').mkdir(parents=True)
for s in SEQ: os.symlink(K / f'label_02/{s}.txt', g / f'label_02/{s}.txt')
(g / 'evaluate_tracking.seqmap.training').write_text(''.join(f'{s} empty 000000 {len(list((K / "image_02" / s).iterdir()))}\n' for s in SEQ))
for t, k in KT:
    dd = root / f'trackers/kitti/kitti_2d_box_train/krt_r{k}/data'; dd.mkdir(parents=True)
    for s in SEQ: os.symlink(O / f'trackeval/{t}/data/{s}.txt', dd / f'{s}.txt')
te = O / 'trackeval_official_krt.json'
subprocess.run([str(Path.home() / '.venvs/trackeval/bin/python'), 'eval/scripts/analysis/trackeval_kitti.py', str(root), str(te)], capture_output=True, text=True)
T = json.load(open(te)); V = json.load(open(R / 'kitti/trackeval_official_v1_v2.json'))
out['trackeval'] = {}
for c in ('car', 'pedestrian'):
    for name, src_ in (('KRT', {k: v for k, v in T.items()}), ('S2', {k: v for k, v in V.items() if k.startswith('v2_')})):
        out['trackeval'].setdefault(c, {})[name] = {mm: [float(np.mean([r[c][mm] for r in src_.values()])), float(min(r[c][mm] for r in src_.values())),
                                                         float(max(r[c][mm] for r in src_.values()))] for mm in ('HOTA', 'DetA', 'AssA', 'MOTA', 'IDF1', 'Recall', 'Prec', 'IDSW')}
    print('TrackEval', c, {n: {mm: round(v[0], 1) for mm, v in x.items()} for n, x in out['trackeval'][c].items()}, flush=True)

# velocity (velocity_kitti_jrdb.py's KITTI view, KRT reps)
VE = 'eval/analysis/velocity_eval.py'; vo = []
def vel(j):
    t, k, s = j; run, _ = run_of(None, 'sins_final_v2/kitti_rt', 'KRT', s, k); o = R / f'velocity/runs/kitti/SINS_{t}_{s}.json'
    o.parent.mkdir(parents=True, exist_ok=True)
    if not o.exists():
        subprocess.run([PY, VE, '--gt-csv', str(IN / f'{s}_gt.csv'), '--odom', str(IN / f'{s}_odom'), '--range', '40', '--camera-only',
                        '--cam-json', str(IN / f'{s}_cam.json'), '--run', str(run), '--out', str(o)], capture_output=True, text=True)
    return o
with ThreadPoolExecutor(6) as ex: vo = list(ex.map(vel, [(t, k, s) for t, k in KT for s in SEQ]))
vp = R / 'velocity/kitti_SINS_KRT_pooled.json'
subprocess.run([PY, VE, '--pool', *[str(f) for f in vo if f.exists()], '--out', str(vp)], capture_output=True, text=True)
vk, vs = json.load(open(vp)), json.load(open(R / 'velocity/kitti_SINS_v2_pooled.json'))
out['velocity'] = dict(runs=sum(f.exists() for f in vo), KRT=vk, S2=vs)
for k in ('own', 'derived'):
    for n, x in (('KRT', vk), ('S2', vs)):
        mv, st = x[k].get('moving', {}), x[k].get('still', {})
        print(f"velocity {k:7s} {n:3s} speed err med {mv.get('speed_err_median')} p90 {mv.get('speed_err_p90')} | heading med {mv.get('heading_err_median_deg')} | "
              f"still spurious {st.get('spurious_motion_share')} (n mov {mv.get('n')}, still {st.get('n')})", flush=True)
json.dump(out, open(O / 'krt_summary.json', 'w'), indent=1, default=float)
print('->', O / 'krt_summary.json')
