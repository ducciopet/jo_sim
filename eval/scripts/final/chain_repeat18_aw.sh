#!/bin/bash
# 6 complete runs of the repeatable SINS (coda_v17sp, sins v10-vehbox da24033) on the Alienware, 26/12; user OK to 6 runs. Windows NOT used for the diagnosis
# (diag25*: w2 10_w2 10_w5 3_w1): 10_w1 (dev), 18_w2 and 2_w3 (unseen: checked, nothing is tuned on them), x2.
# RULES, fixed before the runs: (1) identical fused boxes between the two runs in >= 90% of the scans in 3 of 3 windows (coda_v14bh, sampling17_aw: 40.7% on average);
# (2) mean track age (over scans, then runs) not more than 2 ms above the BH and SP runs of the same windows in sampling17_aw (another day: a check, not an A/B).
# Errors are reported, NOT a verdict on accuracy: that needs a new interleaved A/B. DDS on loopback only, 4 MB buffer. sins is restored at the end by hand.
L=bags/final_scratch/logs; say() { echo "$(date '+%d/%m %T') $*"; }
[ "$(git -C sins rev-parse --short HEAD)" = da24033 ] && [ -z "$(git -C sins status --porcelain -uno)" ] || { say "precondition failed"; exit 1; }
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/repeat18_runs.log
for k in 1 2; do for w in 10_w1 18_w2 2_w3; do
  PROF=coda_v17sp TAG=RF REPS=$k NO=$NASROOT/derived/sins_final/dev/repeat18_aw/coda/RF RES=/tmp/unused_rp18 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $w >> $L/repeat18_runs.log 2>&1 && say "RF $w r$k done" || say "RF $w r$k FAILED"
done; done
powerprofilesctl set balanced; say "ALL DONE"
