#!/bin/bash
# Check of track_bike_max_height in the full pipeline (sins v10-vehbox 090a6f0, coda_v14bh) on the Alienware, 24/12; user OK ("Va bene") to one run
# (16_w1, x1) with the 4 MB DDS receive buffer. Output only: its effect is read on the same run (tracks vs output).
cd /home/duccio/Desktop/jo_sim_sins
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_bh.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q 090a6f0 || exit 1
BUILD > $L/build_bh.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance
PROF=coda_v14bh TAG=BH REPS=1 NO=$NASROOT/derived/sins_final/dev/bike14_aw/coda/BH RES=/tmp/unused_bh CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_4mb.xml MORE_TOPICS='/sins/dbscan_detector/fused/points_thin /sins/lidar/above_ground' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
  bash eval/scripts/final/run_final.sh coda 16_w1 > $L/bike14_runs.log 2>&1 && say "RUNS DONE" || say "RUNS FAILED"
restore; say "ALL DONE"
