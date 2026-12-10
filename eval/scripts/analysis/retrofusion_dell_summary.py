#!/usr/bin/env python3
"""V6 Dell chain (10/12): one-file summary next to the outputs. Reads only run metadata (manifest, det.log, sanity.log), NO accuracy numbers.
Per run: SANITY line, scans in/out, dropped %, load gate, flags, rerun_needed, last 'fused leaves' line of det.log (leaf stamp median/p90, late leaves,
fragments merged, retro seeded leaves / clusters split / parts), preprocessing leaf-sync (within tol %), foreign load during the run.
Totals: retro splits per arm/dataset. sanity.log holds older lines of the same run names (4/12): the LAST occurrence is the V6 one.
usage: retrofusion_dell_summary.py [--out <file>]"""
import argparse, glob, json, os, re
from pathlib import Path

NAS = Path('/mnt/konstanz/datasets_SINS/derived/sins_final/dev/retrofusion_sf_dell')
SC = Path.home() / 'Desktop/jo_sim_sins/bags/final_scratch'
RE_RETRO = re.compile(r'retro: (\d+) seeded leaves, (\d+) clusters split into (\d+) parts')


def sanity(ds):
    last = {}
    for l in open(SC / ds / 'sanity.log'):
        m = re.match(r'(SANITY OK|FAIL\S*|SANITY \S+) (\S+)', l)
        if m:
            last[m.group(2)] = l.strip()
    return last


def one(d, san):
    man = json.load(open(d / 'manifest.json'))
    name = [p.name for p in d.iterdir() if p.is_dir() and not p.name.endswith('_logs')][0]
    det = d / f'{name}_logs' / 'det.log'
    txt = open(det, errors='replace').read() if det.exists() else ''
    fl = [l for l in txt.splitlines() if 'fused leaves:' in l]
    ls = [l for l in txt.splitlines() if 'leaf sync:' in l]
    mr = RE_RETRO.findall(fl[-1]) if fl else []
    r = dict(run=name, dir=d.parent.name + '/' + d.name, sanity=san.get(name, 'NOT FOUND'), scans=man.get('input_scans'),
             outputs=man.get('outputs', {}).get('/sins/tracker/tracks'), dropped_pct=max(man.get('dropped_pct', {'x': 0}).values()),
             gate=man.get('load_gate'), flags=man.get('flags'), rerun_needed=man.get('rerun_needed'),
             foreign_cpu_med=man.get('load_during', {}).get('foreign_cpu_median'),
             fused=fl[-1].split('fused leaves:')[1].strip() if fl else None, leafsync=ls[-1].split('leaf sync:')[1].strip() if ls else None,
             retro=tuple(map(int, mr[0])) if mr else None)
    return r


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out', default=str(NAS / 'V6_DELL_SUMMARY.txt')); a = ap.parse_args()
    L = ['V6 retro-fusion A/B on the Dell: per-run health summary (no accuracy numbers)', f'sins 16bf8c0, arms B0 (coda_v2sf / lab_v2sf) vs RF (coda_v3rfsf / lab_v3rfsf)', '']
    tot = {}
    for ds in ('coda', 'lab'):
        san = sanity(ds)
        L += [f'== {ds}']
        for arm in ('B0', 'RF'):
            runs = sorted(glob.glob(str(NAS / ds / arm / '*_r*')))
            rs = [one(Path(p), san) for p in runs if (Path(p) / 'manifest.json').exists()]
            ok = sum(r['sanity'].startswith('SANITY OK') for r in rs)
            rr = sum(bool(r['rerun_needed']) for r in rs)
            sp = [r['retro'][1] for r in rs if r['retro']]
            tot[(ds, arm)] = (len(rs), ok, rr, sum(sp), sum(r['retro'][0] for r in rs if r['retro']))
            L += [f'-- {ds} {arm}: {len(rs)} runs, SANITY OK {ok}, rerun_needed {rr}, retro clusters split (sum of per-run last values) {sum(sp)}']
            for r in rs:
                L.append(f"{r['dir']:<28s} {r['sanity']:<34s} scans {r['scans']}->{r['outputs']} drop {r['dropped_pct']}% gate {r['gate']} flags {r['flags']} fcpu {r['foreign_cpu_med']}")
                L.append(f"    fused: {r['fused']}")
                L.append(f"    leaf sync: {r['leafsync']}")
        L.append('')
    L += ['== totals (runs, SANITY OK, rerun_needed, retro clusters split, retro seeded leaves)']
    L += [f'{k[0]} {k[1]}: {v}' for k, v in tot.items()]
    Path(a.out).write_text('\n'.join(L) + '\n')
    print('\n'.join(L[-8:]))


if __name__ == '__main__':
    main()
