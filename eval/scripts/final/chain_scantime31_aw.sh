#!/bin/bash
# What the late stamps of CODa's scans are worth: coda_v19pb on the original dev windows (OW) and on the same windows with scan, pose and annotations at their true instant (NW, items <seq>_s<k>,
# eval/datasets/coda_scan_time.py). Alienware, 28/12, user OK to 18 runs. Same binary (sins 8a366fe), one rep, arms interleaved window by window, order swapped at each window.
# FIXED BEFORE THE RUNS: a diagnosis, no profile is adopted from it. Reported per window: e4 and e3 errors (FP + FN + IDSW) of both. "The late stamps cost something" only if NW has fewer errors in at least 7 of
# 9 windows and in the sum; "nothing measurable" otherwise. The two arms have annotations placed differently, each consistent with its own scans.
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_p31.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q 8a366fe || exit 1
BUILD > $L/build_p31.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; D=/home/duccio/datasets_SINS
export DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/scantime31_runs.log
one() { a=$1; it=$2; NR=$D; [ $a = NW ] && { NR=$D/derived/scan80_root; it=${it/_w/_s}; }
  NASROOT=$NR PROF=coda_v19pb TAG=$a REPS=1 NO=$D/derived/sins_final/dev/scantime31_aw/coda/$a RES=/tmp/unused_p31 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/scantime31_runs.log 2>&1 && say "$a $it done" || { say "$a $it FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }; }
F=0; n=0
for w in 10_w3 0_w1 10_w1 0_w2 10_w2 0_w3 10_w4 16_w1 10_w5; do n=$((n+1)); if [ $((n%2)) = 1 ]; then one OW $w; one NW $w; else one NW $w; one OW $w; fi; done
restore; say "ALL DONE, failures $F"
