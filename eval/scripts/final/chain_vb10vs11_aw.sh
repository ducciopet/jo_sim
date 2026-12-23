#!/bin/bash
# A/B coda_v10vb (V10) vs coda_v11vl (V11) on the Alienware, 23/12; user OK ("Si" to 54 runs). SAME binary (sins v10-vehbox 9eab8e9), profiles differ only in
# track_vehicle_box_fit/_reach/_unite. 9 CODa dev windows x3, arms interleaved WINDOW BY WINDOW, order swapped at each rep, 4 MB DDS receive buffer in both.
# points_thin is NOT recorded: a recorder would make the detector publish it in V10 too, and its effect on the point motion vote is what is measured.
# No scoring here (NOSCORE=1): e4 afterwards, on the output and on the raw tracks.
cd /home/duccio/Desktop/jo_sim_sins
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_ab11.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q 9eab8e9 || exit 1
BUILD > $L/build_ab11.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/vb10vs11_runs.log
one() { case $1 in V10) P=coda_v10vb ;; V11) P=coda_v11vl ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$NASROOT/derived/sins_final/dev/vb10vs11_aw/coda/$1 RES=/tmp/unused_ab11 CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_4mb.xml STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $3 >> $L/vb10vs11_runs.log 2>&1 && say "$1 $3 r$2 done" || { say "$1 $3 r$2 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }; }
F=0
for k in 1 2 3; do [ $((k % 2)) = 1 ] && O="V10 V11" || O="V11 V10"; for w in 10_w1 w1 10_w4 w2 10_w2 w3 10_w3 16_w1 10_w5; do for a in $O; do one $a $k $w; done; done; done
restore; say "ALL DONE, failures $F"
