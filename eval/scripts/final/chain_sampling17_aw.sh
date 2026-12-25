#!/bin/bash
# A/B coda_v14bh (BH) vs coda_v17sp (SP = the same + sampling_by_position) on the Alienware, 25/12; user OK to 108 runs. SAME binary (sins v10-vehbox da11ee3).
# 9 CODa dev windows + the 9 unseen ones (seq 2, 3, 18), x3, arms interleaved WINDOW BY WINDOW, order swapped at each rep, 4 MB DDS receive buffer in both.
# RULE, fixed before the runs: e4, FP+FN+IDSW, SP better in >= 19 of 27 on the unseen windows AND not worse in >= 19 of 27 on dev; tracks latency (mean over the
# scans, then over the runs) not more than 2 ms above BH. Four of the 18 windows (18_w1 2_w3 16_w1 3_w1) were already run in repeat17_aw: those runs are not reused.
# Nothing is changed after seeing the unseen windows. No scoring here (NOSCORE=1).
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
PF=eval/results/dev/repeat17_aw/coda_v17sp
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; rm -rf sins/cfg/coda_v17sp; git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_sa17.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] && [ -e $BK/tracker_node ] && [ -e $PF/tracker.yaml ] && [ ! -e sins/cfg/coda_v17sp ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q da11ee3 || exit 1
cp -r $PF sins/cfg/coda_v17sp
BUILD > $L/build_sa17.log 2>&1 || { say "build FAILED"; restore; exit 1; }
# the switches really reach the nodes from the profile
par() { docker exec -u ros jo_sim_sins bash -c "source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash; export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  timeout -s INT 12 ros2 run sins $2 --ros-args --params-file \$(ros2 pkg prefix sins)/share/sins/cfg/$1/$3.yaml > /tmp/par.log 2>&1 & sleep 5; timeout 6 ros2 param get --no-daemon /$2 $4 || tail -3 /tmp/par.log; wait"; }
for p in coda_v14bh coda_v17sp; do a=$(par $p static_structures_node static_structures sampling_by_position 2>&1); b=$(par $p preprocessing_node preprocessing depth_cloud_reliable 2>&1); say "$p: sampling_by_position $a | depth_cloud_reliable $b"
  [ $p = coda_v14bh ] && w=False || w=True; [[ $a == *"$w"* && $b == *False* ]] || { say "switches not as expected"; restore; exit 1; }; done
say "START sins $(git -C sins rev-parse --short HEAD)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/sampling17_runs.log
one() { case $1 in BH) P=coda_v14bh ;; SP) P=coda_v17sp ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$NASROOT/derived/sins_final/dev/sampling17_aw/coda/$1 RES=/tmp/unused_sa17 CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_4mb.xml STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $3 >> $L/sampling17_runs.log 2>&1 && say "$1 $3 r$2 done" || { say "$1 $3 r$2 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }; }
F=0
for k in 1 2 3; do [ $((k % 2)) = 1 ] && O="BH SP" || O="SP BH"; for w in 10_w1 w1 10_w4 w2 10_w2 w3 10_w3 16_w1 10_w5 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3; do for a in $O; do one $a $k $w; done; done; done
restore; say "ALL DONE, failures $F"
