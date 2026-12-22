#!/bin/bash
# CHAIN PS2-NEW on the Alienware (22/12; user OK typed in the Alienware - SINS session: "si" to 54 runs). Confirmation of pair split v2
# on the 9 CODa windows never used for development (seq 2, 3, 18): PS2 = coda_v8ps2 vs G0 = coda_v4slg, SAME binary (sins 1d90c75),
# x3, arms interleaved per rep and alternating which goes first (day drift seen on 22/12, COORDINATION row XP).
# RULE, fixed before the runs: e4 (coda_eval --ignore-order joint), all frames, PS2 wins >= 19/27 on FP+FN+IDSW; a sequence veto
# counts only if it fires in >= 2 views. e3 is reported beside it. No parameter is changed after seeing these windows.
# Smoke = first run (2_w1); any failed run stops the chain and restores paper-v2. All local, no NAS.
cd /home/duccio/Desktop/jo_sim_sins
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_ps2new.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q 1d90c75 || exit 1
BUILD > $L/build_ps2new.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "PS2NEW START sins $(git -C sins rev-parse --short HEAD), detector $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-12) (dev runs: 9eb39be799a6)"
export NASROOT=/home/duccio/datasets_SINS DRY=0 STEREO_TC=1 NOSCORE=1
N=$NASROOT/derived/sins_final/dev/pairsplit2_new_aw/coda; W="2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3"
arm() { local a=$1 k=$2 P; shift 2; case $a in G0) P=coda_v4slg ;; PS2) P=coda_v8ps2 ;; esac
  PROF=$P TAG=$a REPS=$k NO=$N/$a RES=$L/unused_ps2new CODA_RUN="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" bash eval/scripts/final/run_final.sh coda ${@:-$W} \
    || { say "STOP: $a r$k failed"; restore; exit 1; }
  say "$a r$k done"; }
powerprofilesctl set performance
arm PS2 1 2_w1; say "smoke counter 2_w1: $(grep -hoE 'pair split: [0-9]+ of [0-9]+' $N/PS2/2_w1_r1/PS2_*_logs/det.log | tail -1)"
arm PS2 1; arm G0 1; arm G0 2; arm PS2 2; arm PS2 3; arm G0 3
say "PS2NEW RUNS DONE"; restore
bash eval/scripts/final/rescore_local.sh $N eval/results/dev/pairsplit2_new_aw/e3 > $L/rescore_ps2new.log 2>&1
EXTRA="--ignore-order joint" bash eval/scripts/final/rescore_local.sh $N eval/results/dev/pairsplit2_new_aw/e4 >> $L/rescore_ps2new.log 2>&1
say "PS2NEW ALL DONE, scored $(grep -c ^scored $L/rescore_ps2new.log) (54 x 2), failed $(grep -c 'FAILED\|MISSING' $L/rescore_ps2new.log) (the 'testing' views need CODa metadata 2, 3, 18)"
