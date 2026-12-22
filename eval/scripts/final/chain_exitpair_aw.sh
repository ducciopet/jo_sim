#!/bin/bash
# CHAIN EXITPAIR on the Alienware (22/12; user in the Alienware - SINS session: "Riprendi gli sviluppi e i test").
# XP = coda_v9psxc = coda_v8ps2 (selective pair split, passed 31/45 on 22/12) + exit-class heir (track_exit_class_heir_dist 1.0,
# age 2.0; passed 19/27 on the old base on 8/12). Reference = PS2 r1..r5 of 19/12 (same machine, same sins commit 1d90c75).
# 1. SMOKE XP r1 on 10_w4 and 16_w1: stop if no 'exit class heirs: N' > 0. 2. XP r1..r5 on the 9 CODa dev windows, plus
# PS2 r6 as a drift check against r1..r5 (3 days apart). 3. sins rebuilt at paper-v2, compared with the backup. All local, no NAS.
cd /home/duccio/Desktop/jo_sim_sins
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_exitpair.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] && [ -e $BK/tracker_node ] && [ -e sins/cfg/coda_v9psxc/tracker.yaml ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q 1d90c75 || exit 1
BUILD > $L/build_exitpair.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "EXITPAIR START sins $(git -C sins rev-parse --short HEAD), detector $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-12) (PS2 runs: 9eb39be799a6), tracker $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1
D=$NASROOT/derived/sins_final/dev; CR="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh"
arm() { local a=$1 k=$2 P NO RES; shift 2
  case $a in XP) P=coda_v9psxc; NO=$D/exitpair_aw; RES=exitpair_aw ;; PS2) P=coda_v8ps2; NO=$D/pairsplit2_aw; RES=pairsplit2_aw ;; esac
  PROF=$P TAG=$a REPS=$k NO=$NO/coda/$a RES=$L/hostscore_$RES CODA_RUN="$CR" bash eval/scripts/final/run_final.sh coda ${@:-w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1}
  say "$a r$k done"; }
powerprofilesctl set performance
arm XP 1 10_w4 16_w1
C=$(for w in 10_w4 16_w1; do grep -hoE 'exit class heirs: [0-9]+' $D/exitpair_aw/coda/XP/${w}_r1/XP_*_logs/*.log | tail -1; done | tr '\n' ' ')
say "smoke counters (10_w4 16_w1): ${C:-none}"
echo "$C" | grep -qE 'heirs: [1-9]' || { say "EARLY STOP: heirs never used"; restore; exit 0; }
arm XP 1; arm XP 2; arm XP 3; arm PS2 6; arm XP 4; arm XP 5
say "EXITPAIR RUNS DONE"; restore
bash eval/scripts/final/rescore_local.sh $D/exitpair_aw/coda eval/results/dev/exitpair_aw/coda > $L/rescore_exitpair.log 2>&1
say "EXITPAIR ALL DONE, scored $(grep -c ^scored $L/rescore_exitpair.log), failed $(grep -c 'FAILED\|MISSING' $L/rescore_exitpair.log)"
