#!/bin/bash
# Check of the final version of track_vehicle_box_fit, _reach, _unite in the full pipeline (sins v10-vehbox 9eab8e9, coda_v11vl) on the Alienware, 23/12; user OK ("Si")
# to 3 runs (10_w1 10_w4 w1, x1) with the 4 MB DDS receive buffer. The switch is output only: its effect is read on the same run (raw tracks vs output).
cd /home/duccio/Desktop/jo_sim_sins
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_vlb.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q 9eab8e9 || exit 1
BUILD > $L/build_vlb.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance
PROF=coda_v11vl TAG=VL REPS=1 NO=$NASROOT/derived/sins_final/dev/vehbox11b_aw/coda/VL RES=/tmp/unused_vl CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_4mb.xml MORE_TOPICS=/sins/dbscan_detector/fused/points_thin STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
  bash eval/scripts/final/run_final.sh coda 10_w1 10_w4 w1 > $L/vehbox11b_runs.log 2>&1 && say "RUNS DONE" || say "RUNS FAILED"
restore; say "ALL DONE"
