#!/bin/bash
# Ground grid step down (sins v9-groundstep f5c9619) on the Alienware, 22/12; user OK ("SI") to 20 runs: 16_w1 and 10_w2, x5, arms interleaved.
# SAME binary: GS = coda_v9gs, PS2 = coda_v8ps2 (step down off).
cd /home/duccio/Desktop/jo_sim_sins
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_gs.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q f5c9619 || exit 1
BUILD > $L/build_gs.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "GS START sins $(git -C sins rev-parse --short HEAD), detector $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-12) (dev runs: 9eb39be799a6)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1
N=$NASROOT/derived/sins_final/dev/groundstep_aw/coda
arm() { local a=$1 k=$2 P; shift 2; case $a in GS) P=coda_v9gs ;; PS2) P=coda_v8ps2 ;; esac
  PROF=$P TAG=$a REPS=$k NO=$N/$a RES=eval/results/dev/groundstep_aw/coda/$a CODA_RUN="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" bash eval/scripts/final/run_final.sh coda $@ \
    || { say "STOP: $a r$k failed"; restore; exit 1; }
  say "$a r$k $* done"; }
powerprofilesctl set performance
# GS r1 on 16_w1 was done at 17:06-17:10 (first launch). That launch stopped by itself: the step-down counter is printed only with
# preproc_pass_timing on, off in the profile. Activation checked on the output instead: boxes starting > 0.5 m above the feet
# 624 (PS2) -> 266 (GS r1).
arm PS2 1 16_w1; arm GS 1 10_w2; arm PS2 1 10_w2
for k in 2 3 4 5; do for w in 16_w1 10_w2; do arm PS2 $k $w; arm GS $k $w; done; done
say "GS RUNS DONE"; restore; say "GS ALL DONE"
