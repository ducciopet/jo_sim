#!/bin/bash
# CHAIN PAIRSPLIT2 on the Alienware (19/12; user OK typed in the Alienware - SINS session: "Si" to 90 runs + smoke).
# Continues punk's PS2 (stopped 18/12, lab closed). sins v8-pairsplit 1d90c75. SAME binary for both arms:
# PS2 = coda_v8ps2 (pair split on, moving radius 0.8), G0 = coda_v4slg (pair_split_min_length 0 -> code path off; the two
# profiles differ only in those 2 lines of dbscan_detector.yaml). G0 rerun here because punk's G0 reps were punk runs.
# Data local: NASROOT=~/datasets_SINS (copy of the NAS, 18/12). Outputs: ~/datasets_SINS/derived/sins_final/dev/pairsplit2_aw.
# 1. SMOKE: PS2 r1 + G0 r1 on 10_w4; stop if 'pair split: N of' has N = 0. 2. reps 1..5, arms interleaved, 9 CODa dev windows.
cd /home/duccio/Desktop/jo_sim_sins
L=bags/final_scratch/logs; mkdir -p $L
BK=bags/final_scratch/bin_backup_aw_paper_v2
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_pairsplit2_aw.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] || { echo "sins not at paper-v2 220a266, stop"; exit 1; }
mkdir -p $BK && docker exec jo_sim_sins bash -c "cp /home/ros/build/sins/*_node /home/ros/$BK/" || { echo "backup failed"; exit 1; }
git -C sins checkout -q 1d90c75 || { echo "cannot checkout sins 1d90c75"; exit 1; }
BUILD > $L/build_pairsplit_1d90c75_aw.log 2>&1 || { echo "$(date '+%d/%m %T') build 1d90c75 FAILED"; restore; exit 1; }
echo "$(date '+%d/%m %T') PAIRSPLIT2_AW START sins $(git -C sins rev-parse --short HEAD), detector md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-12)"
export NASROOT=/home/duccio/datasets_SINS
N=$NASROOT/derived/sins_final/dev/pairsplit2_aw; F="bash eval/scripts/final/run_final.sh"; export DRY=0 STEREO_TC=1
CR="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh"
arm() { local a=$1 k=$2; shift 2; case $a in G0) P=coda_v4slg ;; PS2) P=coda_v8ps2 ;; esac
  PROF=$P TAG=$a REPS=$k NO=$N/coda/$a RES=eval/results/dev/pairsplit2_aw/coda/$a CODA_RUN="$CR" $F coda ${@:-w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1}
  echo "$(date '+%d/%m %T') $a r$k done"; }
powerprofilesctl set performance
arm PS2 1 10_w4; arm G0 1 10_w4
C=$(grep -hoE 'pair split: [0-9]+ of [0-9]+ candidates cut \([0-9]+ objects seen, [0-9]+ skipped: no moving track\)' $N/coda/PS2/10_w4_r1/PS2_*_logs/det.log | tail -1)
echo "$(date '+%d/%m %T') smoke counter: ${C:-none}"
if ! echo "$C" | grep -qE 'pair split: [1-9]'; then echo "$(date '+%d/%m %T') EARLY STOP: pair split not reached"; powerprofilesctl set balanced; restore; echo stop > $L/pairsplit2_aw.done; exit 0; fi
[ -e $L/pairsplit2_aw.smoke_only ] && { echo "$(date '+%d/%m %T') SMOKE ONLY requested, stop"; powerprofilesctl set balanced; restore; exit 0; }
for k in 1 2 3 4 5; do arm PS2 $k; arm G0 $k; done
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') PAIRSPLIT2_AW RUNS DONE"
restore; echo done > $L/pairsplit2_aw.done
