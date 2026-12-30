#!/usr/bin/env python3
"""Folder of links that looks like <SINS_DATA>/derived but holds the runs behind rescore_30dec_frontcal (SINS finals from the run paths stored in
its JSONs, corrected ground truth of 0/10/11/12, the new EMMC): lets event_views.py --child velocity_coda_e4 read them unchanged.
usage: frontcal_overlay.py <rescore dir> <overlay dir>   then SINS_DATA=<overlay> event_views.py --child velocity_coda_e4 ..."""
import json, sys
from pathlib import Path
R, O = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve() / 'derived'; D = Path('/media/duccio/KINGSTON/datasets_SINS/derived')
def ln(a, b): b.parent.mkdir(parents=True, exist_ok=True); b.unlink(missing_ok=True); b.symlink_to(a)
for x in D.iterdir():
    if x.name not in ('sins_final_v2', 'coda_windows', 'baselines_out'): ln(x, O / x.name)
for x in (D / 'coda_windows').iterdir(): ln(x, O / 'coda_windows' / x.name)
for x in (D / 'frontcal_root/derived/coda_windows').iterdir(): ln(x, O / 'coda_windows' / x.name)
for x in (D / 'baselines_out').iterdir():
    if x.name != 'eagermot_mc_out': ln(x, O / 'baselines_out' / x.name)
for x in (D / 'baselines_out/eagermot_mc_out').iterdir(): ln(x, O / 'baselines_out/eagermot_mc_out' / x.name)
for x in (D / 'baselines_frontcal_30dec/trackers/new').glob('EMMC_*.csv'): ln(x, O / f'baselines_out/eagermot_mc_out/eagermot_coda{x.stem[5:]}.csv')
n = 0
for f in (R / 'joint/old_sins/e3').glob('S2*.json'):
    r = Path(json.load(open(f))['config']['run']); assert r.exists(), r; t, w = f.stem.split('_', 1); k = 1 if t == 'S2' else int(t[3:]); ln(r, O / f'sins_final_v2/coda/{w}_r{k}' / r.name); n += 1
print('SINS runs linked', n)
