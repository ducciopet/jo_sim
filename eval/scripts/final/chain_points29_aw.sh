#!/bin/bash
# coda_v19pb = coda_v17sp + track_points_by_box (points of the motion vote from a compact, reliable cloud chosen by stamp; sins v10-vehbox 8a366fe) on the Alienware, 27/12.
# User OK to 6 runs: the first (10_w1, both clouds recorded, bags/final_scratch/diag27a) went into the check of points_by_box_check.py; these are the other 5. Dev windows only.
# RULES, fixed before the runs: (1) the tracker finds the points of its boxes in every scan of every run (0 missing in its log); (2) mean track age of each window not more than
# 1 ms above the coda_v17sp runs of timing27_aw (the day before: a check, not an A/B). Errors are reported beside those of the 3 coda_v17sp reps: the step changes the tracks
# only in the scans where the old cloud was missing, so they should not leave that range by more than a few; no accuracy gain is expected or claimed.
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_p29.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 8a366fe ] && [ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q 8a366fe || exit 1
BUILD > $L/build_p29.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/points29_runs.log
one() { case $1 in PB) P=coda_v19pb ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$NASROOT/derived/sins_final/dev/points29_aw/coda/$1 RES=/tmp/unused_p29 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $3 >> $L/points29_runs.log 2>&1 && say "$1 $3 r$2 done" || { say "$1 $3 r$2 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }; }
F=0
for q in "1 10_w1" "1 w1" "1 16_w1" "2 10_w1" "2 w1"; do one PB $q; done
restore; say "ALL DONE, failures $F"
