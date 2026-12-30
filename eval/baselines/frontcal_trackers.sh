#!/bin/bash
# EagerMOT, EMMC, DeepFusionMOT on the 14 windows, CPU, image baselines-em:sins_em. First the OLD inputs: outputs must equal the archived ones
# (columns compared numerically); then the corrected inputs. usage: frontcal_trackers.sh <out dir>
cd "$(dirname "$0")/../.." || exit 1; O=$1; B=$PWD/bags; mkdir -p "$O"/{repro,new}
W="0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 11_w1 11_w2 11_w3 12_w1 12_w2 12_w3"
docker run --rm -v "$B":/b:ro -v "$O":/o baselines-em:sins_em bash -c "
E=eagermot/run_eagermot_jo.py; M=eagermot/run_eagermot_coda_mc.py; D=deepfusionmot/run_deepfusionmot_coda.py
for w in $W; do
 python \$E /b/eagermot_out/in_coda\$w.json /o/repro/EM_\$w.csv; python \$M /b/deepfusionmot_out/in_coda\$w.json /o/repro/EMMC_\$w.csv; python \$D /b/deepfusionmot_out/in_coda\$w.json /o/repro/DFM_\$w.csv
 python \$E /o/in/em/in_coda\$w.json /o/new/EM_\$w.csv; python \$M /o/in/mc/in_coda\$w.json /o/new/EMMC_\$w.csv; python \$D /o/in/mc/in_coda\$w.json /o/new/DFM_\$w.csv
done" > "$O/run.log" 2>&1; echo "rc $?"
python3 - "$O" <<'P'
import sys, pandas as pd, numpy as np; O = sys.argv[1]
for m, p in (('EM', 'eagermot_out/eagermot'), ('EMMC', 'eagermot_mc_out/eagermot'), ('DFM', 'deepfusionmot_out/deepfusionmot')):
    for w in '0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 11_w1 11_w2 11_w3 12_w1 12_w2 12_w3'.split():
        a, b, c = pd.read_csv(f'bags/{p}_coda{w}.csv'), pd.read_csv(f'{O}/repro/{m}_{w}.csv'), pd.read_csv(f'{O}/new/{m}_{w}.csv')
        same = a.shape == b.shape and all((np.allclose(a[k], b[k], atol=1e-3, equal_nan=True) if a[k].dtype.kind in 'fi' else (a[k].fillna('') == b[k].fillna('')).all()) for k in a)
        print(m, w, 'archived', len(a), 'reproduced', len(b), 'EQUAL' if same else 'DIFFERENT', '| corrected', len(c))
P
