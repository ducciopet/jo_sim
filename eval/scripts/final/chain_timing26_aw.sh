#!/bin/bash
# 6 complete runs of coda_v18ta (camera frames at their own instant, sins v10-vehbox 4bfe6d9) on the Alienware, 26/12; user OK to 6 runs. Same windows as repeat18_aw: 10_w1 (dev), 18_w2 and 2_w3 (unseen:
# checked, nothing is tuned on them), x2.
# RULES, fixed before the runs: (1) identical fused boxes between the two runs in >= 90% of the scans in 3 of 3 windows; (2) no scan above 100 ms (RF: 3.3% in 10_w1);
# (3) mean track age (over scans, then runs) not above the RF runs of repeat18_aw (34.7 ms; same day, not interleaved). Errors are reported, NOT a verdict on accuracy: that needs an interleaved A/B on 18 windows.
L=bags/final_scratch/logs; say() { echo "$(date '+%d/%m %T') $*"; }
[ "$(git -C sins rev-parse --short HEAD)" = 4bfe6d9 ] && [ -z "$(git -C sins status --porcelain -uno)" ] || { say "precondition failed"; exit 1; }
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/timing26_runs.log
for k in 1 2; do for w in 10_w1 18_w2 2_w3; do
  PROF=coda_v18ta TAG=TA REPS=$k NO=$NASROOT/derived/sins_final/dev/timing26_aw/coda/TA RES=/tmp/unused_t26 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $w >> $L/timing26_runs.log 2>&1 && say "TA $w r$k done" || say "TA $w r$k FAILED"
done; done
powerprofilesctl set balanced; say "ALL DONE"
