#!/usr/bin/env python3
"""RETROFUSION_SF A/B verdict (V6, Dell 10/12): RF (fusion_retro_leaves) vs B0, both with the leaf-sync stall fix, same binary
sins 16bf8c0, CODa dev x3 + lab x3 (chain_retrofusion_sf_ab_dell.sh). Env NASROOT (default /mnt/nas-imperatore/datasets_SINS)
and TAGDIR (default retrofusion_sf_dell). Latency is absent on the Dell (manifests without it are skipped). Pure analysis of the run outputs.
1) decision rule (rq_cmp.py, as EXITCLASS): e3 paired sign test 19/27 on FP+FN+IDSW, pooled MOTA, per-seq veto; also e3 testing,
   e3ib, pdprev, state;
2) pooled FP, FN, IDSW and PD / D F1 (state and pdprev) per arm, mean (range) over reps;
3) retro counters per RF run: last "retro: S seeded leaves, C clusters split into P parts" in det.log;
4) missed persons by cause (person_misses.py rules, e3 merged): share "swallowed / merged" per arm;
5) latency / drops from the manifests;
6) lab no-regression: pooled and per-seq MOTA (mocap main) per rep.
-> eval/results/dev/<TAGDIR>/retrofusion_verdict.{json,log}"""
import json, os, statistics as st, subprocess, sys, re, argparse
from collections import Counter
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import person_misses as PM   # noqa: E402
NR = os.environ.get('NASROOT', '/mnt/nas-imperatore/datasets_SINS'); TD = os.environ.get('TAGDIR', 'retrofusion_sf_dell')
N = Path(NR) / 'derived/sins_final/dev' / TD; R = Path('eval/results/dev', TD).resolve()
W = Path(NR) / 'derived/coda_windows'; PY = sys.executable
WS = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']; ARMS = ['B0', 'RF']
LS = ['20260519_19' + x for x in ('42', '45', '47', '49', '50', '52')]
win = lambda w: f'coda{w}' if '_' in w else f'coda0_{w}'
tag = lambda a, k: a if k == 1 else f'{a}r{k}'


def sel(a, w, k):
    d = N / 'coda' / a / f'{w}_r{k}'; s = d / 'selected.json'
    rr = s.exists() and json.load(open(s)).get('use', 'orig') == 'rerun'
    return rr, (N / 'coda' / a / f'{w}_r{k}_rerun' if rr else d)


def misses(job):
    a, w, k = job; rr, d = sel(a, w, k); t = tag(a, k)
    run = next(b for b in d.glob(f'{t}_v2_{win(w)}') if b.is_dir())
    cfgj = json.load(open(R / 'coda' / a / 'e3' / f'{t}_{w}{"_rerun" if rr else ""}.json'))
    A = argparse.Namespace(**cfgj['config']); A.gt = str(W / f'{win(w)}_gt.csv'); A.odom = str(W / f'{win(w)}_odom'); A.run = str(run)
    CE, M = PM.CE, PM
    odom = M.load_odometry(A.odom); gt, ign, frames, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = M.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, frames, odom, CE.odom_ground_z(A.odom), A)
    raw = M.pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]; cls = raw.groupby('track_id')['class'].first().to_dict()
    cfg = M.EvalConfig(match_dist=A.match_dist, label_mode='merged', skip_missing_gt=False)
    grid = M.make_grid(gt, cfg); G = M.sample_gt(gt, grid, cfg); P = M.sample_pred(pred, grid, cfg)
    po = M.objects(pred); pbox = {(int(tt), int(i)): (x, y, l, ww, yw) for tt, i, x, y, l, ww, yw in
                                  zip(po['t_ns'], po['track_id'], po['x'], po['y'], po['l'], po['w'], po['yaw'])}
    pt = np.unique(po['t_ns'].to_numpy()) if len(po) else np.array([], int)
    TT, TB = M.boxes(run, '/sins/tracker/tracks'); DT, DB = M.boxes(run, '/sins/dbscan_detector/fused/detections3d')
    cnt = Counter(); n = 0; fn = 0; fn_all = 0
    for tg, gts, preds in zip(grid, G, P):
        m, _ = M._match(gts, preds, cfg.match_dist); mg = {i for i, _, _ in m}; mp = {j: i for i, j, _ in m}; fn_all += len(gts) - len(m)
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        for i, (gid, x, y, _) in enumerate(gts):
            if cls.get(gid) != 'Pedestrian': continue
            n += 1
            if i in mg: continue
            fn += 1; dd = [np.hypot(p[1] - x, p[2] - y) for p in preds]; cause = None
            for j, p in enumerate(preds):
                b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
                if (b and M.contains(b, x, y)) or (dd[j] <= cfg.match_dist and j in mp and mp[j] != i): cause = 6; break
            if cause is None and any(1.0 < q <= 2.5 for q in dd): cause = 5
            if cause is None:
                tr = [b for b in M.at(TT, TB, tg) if np.hypot(b[0] - x, b[1] - y) <= 1.0 or M.contains(b, x, y)]
                cause = 4 if any(b[5] == 'static' for b in tr) else (3 if tr else None)
            if cause is None:
                de = [b for b in M.at(DT, DB, tg) if np.hypot(b[0] - x, b[1] - y) <= 1.0 or M.contains(b, x, y)]
                cause = 2 if de else 1
            cnt[cause] += 1
    return dict(arm=a, w=w, k=k, person_rows=n, person_fn=fn, causes=dict(cnt), fn_check=[fn_all, cfgj['metrics']['merged']['fn']])


if __name__ == '__main__':
    out = {}
    r = subprocess.run([PY, 'eval/scripts/analysis/rq_cmp.py', 'B0', 'RF'], env=dict(os.environ, NO=str(N / 'coda'), RES=str(R / 'coda')), capture_output=True, text=True)
    out['rule'] = r.stdout; print('=== 1) decision rule RF vs B0\n' + r.stdout + r.stderr[-400:])

    print('=== 2) pooled counts and state F1')
    for a in ARMS:
        reps = []
        for k in (1, 2, 3):
            def J(view, w):
                rr, _ = sel(a, w, k); return json.load(open(R / 'coda' / a / view / f'{tag(a, k)}_{w}{"_rerun" if rr else ""}.json'))['metrics']['full']
            e3 = [J('e3', w) for w in WS]; s = {x: sum(m[x] for m in e3) for x in ('fp', 'fn', 'idsw', 'num_gt')}; f1 = {}
            for view in ('state', 'pdprev'):
                C = {}
                for w in WS:
                    for g, row in J(view, w)['confusion'].items():
                        for p, nn in row.items(): C.setdefault(g, {}).setdefault(p, 0); C[g][p] += nn
                for c in ('dynamic', 'potentially_dynamic'):
                    tp = C.get(c, {}).get(c, 0); rown = sum(C.get(c, {}).values()); col = sum(C.get(g, {}).get(c, 0) for g in C)
                    pr, rc = (tp / col if col else 0), (tp / rown if rown else 0); f1[f'{view}_{c}'] = 100 * 2 * pr * rc / (pr + rc) if pr + rc else 0.0
            reps.append(dict(s, mota=100 * (1 - (s['fp'] + s['fn'] + s['idsw']) / s['num_gt']), **f1))
        out[f'counts_{a}'] = reps
        mm = lambda key: f"{np.mean([x[key] for x in reps]):.1f} ({min(x[key] for x in reps):.1f}-{max(x[key] for x in reps):.1f})"
        print(f"{a}: MOTA {mm('mota')} FP {mm('fp')} FN {mm('fn')} IDSW {mm('idsw')} | F1 PD state {mm('state_potentially_dynamic')} "
              f"pdprev {mm('pdprev_potentially_dynamic')} | F1 D state {mm('state_dynamic')}")

    print('=== 3) retro counters (RF, last log line per run)')
    LC = {}
    for w in WS:
        for k in (1, 2, 3):
            _, d = sel('RF', w, k); logs = list(d.glob('RF*_logs/det.log')); txt = logs[0].read_text(errors='replace') if logs else ''
            m = re.findall(r'retro: (\d+) seeded leaves, (\d+) clusters split into (\d+) parts', txt)
            LC[f'{w}_r{k}'] = dict(zip(('seeded', 'split', 'parts'), map(int, m[-1]))) if m else None
    tot = {x: sum(v[x] for v in LC.values() if v) for x in ('seeded', 'split', 'parts')}
    out['retro'] = dict(per_run=LC, total=tot); print(tot, 'runs without counters:', [k for k, v in LC.items() if v is None])

    print('=== 4) missed persons by cause (e3 merged)')
    with ProcessPoolExecutor(4) as ex: MR = list(ex.map(misses, [(a, w, k) for a in ARMS for w in WS for k in (1, 2, 3)]))
    bad = [m for m in MR if m['fn_check'][0] != m['fn_check'][1]]; print('FN mismatches:', len(bad))
    for a in ARMS:
        rs = [m for m in MR if m['arm'] == a]; rows = sum(m['person_rows'] for m in rs); fn = sum(m['person_fn'] for m in rs)
        c = {PM.CAUSES[cc]: sum(m['causes'].get(cc, 0) for m in rs) for cc in PM.CAUSES}
        out[f'misses_{a}'] = dict(person_rows=rows, fn=fn, fn_share=fn / rows, causes=c, swallowed_share_of_fn=c['swallowed / merged'] / fn,
                                  swallowed_share_of_rows=c['swallowed / merged'] / rows)
        print(a, f'person rows {rows} FN {fn} ({100 * fn / rows:.1f}%) swallowed {c["swallowed / merged"]} ({100 * c["swallowed / merged"] / fn:.1f}% of FN)', c)
    out['misses_runs'] = MR

    print('=== 5) latency / drops')
    for a in ARMS:
        med, p90, drop = [], [], []
        for w in WS:
            for k in (1, 2, 3):
                m = sel(a, w, k)[1] / 'manifest.json'
                j = json.load(open(m)) if m.exists() else {}
                if j.get('dropped_pct'): drop.append(max(j['dropped_pct'].values()))
                if (j.get('latency_ms') or {}).get('median') is not None:
                    med.append(j['latency_ms']['median']); p90.append(j['latency_ms']['p90'])
        out[f'lat_{a}'] = dict(n=len(med), med=st.median(med) if med else None, p90_med=st.median(p90) if p90 else None, drop_max=max(drop) if drop else None)
        print(a, out[f'lat_{a}'])

    print('=== 6) lab no-regression (mocap main)')
    lab = {}
    for a in ARMS:
        for k in (1, 2, 3):
            t = tag(a, k); tt = dict(fp=0, fn=0, idsw=0, num_gt=0); per = {}
            for s in LS:
                m = json.load(open(R / 'lab' / a / 'mocap' / s / t / 'metrics.json'))['main']; per[s[-4:]] = round(100 * m['mota'], 1)
                for x in tt: tt[x] += m[x]
            lab[t] = dict(per_seq=per, pooled_mota=round(100 * (1 - (tt['fp'] + tt['fn'] + tt['idsw']) / tt['num_gt']), 2), **tt)
            print(t, per, 'pooled', lab[t]['pooled_mota'], tt)
    LL = {}
    for k in (1, 2, 3):
        d = N / 'lab' / 'RF'
        for s in LS:
            lg = list((d / f'{s}_r{k}').glob('RF*_logs/det.log')); txt = lg[0].read_text(errors='replace') if lg else ''
            m = re.findall(r'retro: (\d+) seeded leaves, (\d+) clusters split into (\d+) parts', txt); LL[f'{s}_r{k}'] = list(map(int, m[-1])) if m else None
    lab['retro_RF'] = LL; out['lab'] = lab
    for a in ARMS: print(a, 'mean pooled %.1f' % np.mean([lab[tag(a, k)]['pooled_mota'] for k in (1, 2, 3)]))
    print('lab RF retro seeded/split/parts', {k: v for k, v in LL.items()})
    json.dump(out, open(R / 'retrofusion_verdict.json', 'w'), indent=1, default=float)
