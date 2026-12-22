#!/usr/bin/env python3
"""Replicable re-scoring of every coda_eval JSON behind the paper tables (22/12/2026, LOQ - SINS), under both rules:
  before = the rule of the current paper (e3): predictions in ignore regions / out of range are dropped BEFORE matching;
           each re-scored file is compared with the stored JSON (all counts of the 3 levels) -> replicability check
  joint  = e4 (coda_eval --ignore-order joint, 99149170): association against scored + ignored GT first.
The coda_eval command is rebuilt from the 'config' stored in each JSON; only missing paths are remapped (NAS -> SINS_DATA,
the Kingston copy; bags/final_scratch/... -> derived/sins_final_v2, coda_windows, final_inputs/jrdb). Nothing is overwritten:
output = <out>/<before|joint>/<set>/<view>/<file>.json. CPU only.
usage: rescore_e4.py --out eval/results/rescore_22dec [--sets unseen,...] [--jobs 8] [--limit N] [--list]"""
import argparse, json, os, re, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); R = J / 'eval/results'
SD = Path(os.environ.get('SINS_DATA', '/media/duccio/KINGSTON/datasets_SINS')); D = SD / 'derived'; EB = D / 'baselines_ext/eval_final'
S2 = r'^S2(r\d)?_'
SETS = {   # name: (dir, views, file regex)
    'unseen_sins': (R / 'final_v2/coda_new', ['e3', 'e3/test', 'state', 'pdprev', 'pdprev/test', 'e3ib', 'dyn0.2', 'dyn0.4'], S2),
    'unseen_base': (EB / 'coda_new', ['e3', 'e3/test', 'state', 'state_raw', 'pdprev', 'pdprev/test', 'e3ib'], r'^(EMMC|EM|ST|DFM|CPZ1|CPZ10|DBXF\d?|MDETF\d?)_'),
    'unseen_dbxstate': (R / 'final_v2/review/state_dbx', None, r'.'),
    'all360': (R / 'final_v2/review/all360', None, r'.'),
    'lvdot_v3': (R / 'final_v2/review/lvdot_v3', ['e3', 'e3/test', 'state', 'state_raw', 'pdprev', 'pdprev/test', 'all360'], r'.'),
    'old_sins': (R / 'final_v2/coda', ['e3', 'e3/test', 'state', 'pdprev', 'pdprev/test', 'dyn0.2', 'dyn0.4'], S2),
    'old_base': (R / 'coda_e3', ['.', 'test'], r'^(EMMC|EM|ST|DFM|DBX|MDET)_(w\d|1[0126]_w\d)\.json'),
    'old_cpz': (R / 'coda_e3', ['.', 'test'], r'^CPZ10_(w\d|1[0126]_w\d)\.json'),
    'pdprev_raw': (R / 'final_v2/baselines_pdconv/pdprev_raw', None, r'.'),
    'jrdb_sins': (R / 'final_v2/jrdb', ['e3', 'state'], S2),
    'jrdb_st': (R / 'final_v2/jrdb_crossdomain', ['e3'], r'.'),
    'jrdb_base': (R / 'laptop_baselines/jrdb', ['.'], r'^(dynablox|mdetector)F'),
    'causal': (R / 'final_v2/review/gt_causal', ['trailing', 'buf0.7', 'buf1.2'], r'.'),
    'dfm_fov': (R / 'final_v2/analysis/dfm_fov_split', None, r'.'),
    'ablation': (R / 'ablation_v2', [f'{a}/{d}/{v}' for a in 'PSLDAMOZT' for d in ('coda', 'coda_new') for v in ('e3', 'state')], r'^A2'),
    'forelab': (R / 'forelab/coda_eval_calib', ['e3', 'state', 'pdprev'], r'.'),
}
IDX = {}


def index():
    for root in (D / 'sins_final_v2/coda_new', D / 'sins_final_v2/coda', D / 'sins_final_v2/jrdb', *(D / 'sins_ablation_v2').glob('?/coda'), *(D / 'sins_ablation_v2').glob('?/coda_new')):
        for r in sorted(root.iterdir()):
            if r.is_dir():
                for x in r.iterdir():
                    if not x.name.endswith('_logs'): IDX.setdefault(x.name, x)
    for root in ('baselines_ext/deepfusionmot', 'baselines_ext/eagermot', 'baselines_ext/unimt_coda', 'baselines_out', 'baselines_ext/dynablox', 'baselines_ext/mdetector'):
        for x in (D / root).rglob('*'):
            if x.is_file() and x.suffix in ('.csv', '.bag'): IDX.setdefault(('b', x.name), x)

    # DFM inside / outside the camera FOV: GT split by in_fov (the command of 18/12; its scratch files were lost)
    import pandas as pd
    G = J / 'bags/rescore_cache/dfm_fov'; G.mkdir(parents=True, exist_ok=True)
    for w in 'coda2_w1 coda2_w2 coda2_w3 coda2_w4 coda3_w1 coda3_w2 coda18_w1 coda18_w2 coda18_w3'.split():
        if not (G / f'gtout_{w}.csv').exists():
            g = pd.read_csv(D / f'coda_windows/{w}_gt.csv', dtype={'state': str}, keep_default_na=False); f = g.in_fov.astype(str) == 'True'
            g[f].to_csv(G / f'gtin_{w}.csv', index=False); g[~f].to_csv(G / f'gtout_{w}.csv', index=False)
        for x in ('in', 'out'): IDX[f'gt{x}_{w}.csv'] = G / f'gt{x}_{w}.csv'


def fix(p):
    if p is None: return None
    q = re.sub(r'^/mnt/(nas-imperatore|konstanz|nas)/datasets_SINS', str(SD), str(p))
    if Path(q).exists(): return q
    b = Path(q).name
    for c in (IDX.get(b), D / 'coda_windows' / b, D / 'final_inputs/jrdb' / b, IDX.get(('b', b))):
        if c and Path(c).exists(): return str(c)
    raise FileNotFoundError(p)


def command(cfg, order, out):
    cmd = [sys.executable, 'eval/scripts/analysis/coda_eval_cached.py']
    for k, v in cfg.items():
        if k in ('out', 'ignore_order') or v is None or v is False: continue
        if k == 'coda_root': v = str(SD / 'CODa')
        if k in ('run', 'gt', 'odom', 'extra_ignore', 'cam_json', 'ignore_gt'): v = fix(v)
        cmd += ['--' + k.replace('_', '-')] + ([] if v is True else [str(v)])
    return cmd + ['--ignore-order', order, '--out', str(out)]


def differs(a, b, path=''):
    """Leaves of the stored metrics that the new JSON does not reproduce (keys missing in the new file count)."""
    if isinstance(a, dict):
        return [x for k in a for x in (differs(a[k], b[k], f'{path}/{k}') if isinstance(b, dict) and k in b else [f'{path}/{k}:missing'])]
    if isinstance(a, list):
        return [path] if len(a) != len(b) or any(differs(x, y) for x, y in zip(a, b)) else []
    if isinstance(a, float) or isinstance(b, float):
        return [] if (a != a and b != b) or abs(a - b) <= 1e-9 * max(1, abs(a)) else [path]
    return [] if a == b else [path]


def one(job):
    name, view, f, order, o = job; t = time.time()
    try:
        stored = json.load(open(f)); cmd = command(stored['config'], order, o); o.parent.mkdir(parents=True, exist_ok=True)
        if not o.exists():
            tmp = o.with_suffix('.tmp'); cmd[-1] = str(tmp)
            r = subprocess.run(cmd, capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS='1', CODA_EVAL_CACHE=str(J / 'bags/rescore_cache'), OPENBLAS_NUM_THREADS='1'))
            if r.returncode: return dict(job=[name, view, f.name, order], err=r.stderr[-300:])
            tmp.rename(o)
        d = differs(stored['metrics'], json.load(open(o))['metrics']) if order == 'before' else None
        return dict(job=[name, view, f.name, order], diff=d, s=round(time.time() - t, 1), cmd=' '.join(cmd))
    except Exception as e: return dict(job=[name, view, f.name, order], err=repr(e))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out', required=True); ap.add_argument('--sets'); ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--limit', type=int); ap.add_argument('--list', action='store_true'); a = ap.parse_args(); index(); jobs = []
    for n, (d, views, rx) in SETS.items():
        if a.sets and n not in a.sets.split(','): continue
        vs = views or sorted({str(p.parent.relative_to(d)) for p in d.rglob('*.json')})
        for v in vs:
            fs = [p for p in sorted((d / v).glob('*.json')) if re.search(rx, p.name) and 'config' in json.load(open(p))]
            print(n, v, len(fs)); fs = fs[:a.limit] if a.limit else fs
            jobs += [(n, v, p, o, Path(a.out).resolve() / o / n / v / p.name) for p in fs for o in ('before', 'joint')]
    print('jobs', len(jobs), flush=True)
    if a.list: return
    res = []
    with ThreadPoolExecutor(a.jobs) as ex:
        for i, r in enumerate(ex.map(one, jobs)):
            res.append(r)
            if r.get('err') or r.get('diff'): print('ERR ' + str(r['job']) + r['err'] if r.get('err') else f"DIFF {r['job']} {r['diff'][:6]}", flush=True)
            if i % 100 == 99: print(i + 1, 'done', flush=True)
    json.dump(res, open(Path(a.out) / f"log_{(a.sets or 'all').replace(',', '+')}{'_test' if a.limit else ''}.json", 'w'), indent=0)
    b = [r for r in res if r['job'][3] == 'before']
    print(f"END jobs {len(res)} errors {sum('err' in r for r in res)} | before: {len(b)} files, identical {sum(r.get('diff') == [] for r in b)}, different {sum(bool(r.get('diff')) for r in b)} | max s {max(r.get('s', 0) for r in res)}")


if __name__ == '__main__': main()
