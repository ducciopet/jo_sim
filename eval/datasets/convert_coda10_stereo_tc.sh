#!/bin/bash
# Seq 10 stereo bags with the time correction (14/12): +0.38 s = median of the GT-free flow_lag offsets on 10_w1..w5
# (+0.34 +0.38 +0.40 +0.44 +0.36; front ZED and seqs 0/3/11/16 within 0.1 s). Output bags/coda/coda10_<w>_stereo_tc.
cd $(dirname $0)/../..
R=/mnt/nas-imperatore/datasets_SINS/CODa
for w in ${@:-w1 w2 w3 w4 w5}; do
  out=bags/coda/coda10_${w}_stereo_tc; [ -e $out/metadata.yaml ] && continue; rm -rf "${out:?}"
  python3 eval/datasets/coda_stereo_bag.py $R bags/coda/coda10_${w}_gt.json $out --time-offset 0.38 2>&1 | tail -1
done
echo "$(date +%T) tc done"
