#!/bin/bash
# A/B coda_v14bh (BH) vs coda_v15fb (FB) on the Alienware, 24/12; user OK ("Si" to 108 runs). SAME binary (sins v10-vehbox f3a5f1f), profiles differ only in
# track_free_before_share 0.5. 9 CODa dev windows + the 9 unseen ones (seq 2, 3, 18), x3, arms interleaved WINDOW BY WINDOW, order swapped at each rep, 4 MB
# DDS receive buffer in both. RULE, fixed before the runs: e4, FP+FN+IDSW, FB better in >= 19 of 27 on the unseen windows AND not worse in >= 19 of 27 on dev.
# Nothing is changed after seeing the unseen windows. No scoring here (NOSCORE=1).
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_fb15.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q f3a5f1f || exit 1
BUILD > $L/build_fb15.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/free15_runs.log
one() { case $1 in BH) P=coda_v14bh ;; FB) P=coda_v15fb ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$NASROOT/derived/sins_final/dev/free15_aw/coda/$1 RES=/tmp/unused_fb15 CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_4mb.xml STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $3 >> $L/free15_runs.log 2>&1 && say "$1 $3 r$2 done" || { say "$1 $3 r$2 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }; }
F=0
for k in 1 2 3; do [ $((k % 2)) = 1 ] && O="BH FB" || O="FB BH"; for w in 10_w1 w1 10_w4 w2 10_w2 w3 10_w3 16_w1 10_w5 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3; do for a in $O; do one $a $k $w; done; done; done
restore; say "ALL DONE, failures $F"
