#!/bin/bash
# SMOKE of the thin class gate (sins v9-thinclass f4c4933, coda_v9thin) on the Alienware, 22/12: 2 runs, 10_w1 and 16_w1 (the two poles).
cd /home/duccio/Desktop/jo_sim_sins
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_thin.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q f4c4933 || exit 1
BUILD > $L/build_thin.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "THIN START sins $(git -C sins rev-parse --short HEAD), detector $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-12) (dev runs: 9eb39be799a6)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1
N=$NASROOT/derived/sins_final/dev/thinclass_aw/coda; W="2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3"
arm() { local a=$1 k=$2 P; shift 2; case $a in TC) P=coda_v9thin ;; esac
  PROF=$P TAG=$a REPS=$k NO=$N/$a RES=$L/unused_thin CODA_RUN="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" bash eval/scripts/final/run_final.sh coda ${@:-$W} \
    || { say "STOP: $a r$k failed"; restore; exit 1; }
  say "$a r$k done"; }
powerprofilesctl set performance
while [ -e $L/thin.wait ]; do sleep 3; done   # CPU-heavy scoring still running: no run beside it
arm TC 1 10_w1 16_w1
say "THIN RUNS DONE"; restore
say "THIN ALL DONE"
