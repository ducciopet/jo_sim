#!/bin/bash
# coda_v19pb (PB) against coda_v17sp (SP), interleaved, 16_w1 only: rule 2 of points29_aw (mean track age) failed there with one run against reps of the day before. Alienware, 27/12.
# User OK to 4 runs, order SP PB PB SP (swapped per rep), same binary (sins 8a366fe).
# RULE, fixed before the runs: the mean track age over the 2 PB runs is not more than 1 ms above the mean over the 2 SP runs. If it passes (and no scan lacks its points)
# coda_v19pb becomes the development base (user OK). No runs are added afterwards to reach it.
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_p30.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 8a366fe ] && [ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q 8a366fe || exit 1
BUILD > $L/build_p30.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/pbage30_runs.log
one() { case $1 in PB) P=coda_v19pb ;; SP) P=coda_v17sp ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$NASROOT/derived/sins_final/dev/pbage30_aw/coda/$1 RES=/tmp/unused_p30 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $3 >> $L/pbage30_runs.log 2>&1 && say "$1 $3 r$2 done" || { say "$1 $3 r$2 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }; }
F=0
for q in "SP 1" "PB 1" "PB 2" "SP 2"; do one $q 16_w1; done
restore; say "ALL DONE, failures $F"
