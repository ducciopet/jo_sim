#!/bin/bash
# CHAIN PAIRSPLIT2 (18/12; user OK typed in the Punk session: "Prova v2 selettiva", COORDINATION row PS2).
# sins v8-pairsplit 1d90c75 (on top of c9bc2c7 = G0, detector-only change): pair split v1 + pair_split_moving_radius 0.8 (cut only
# within 0.8 m of the predicted position of a DYNAMIC track). PS2 = coda_v8ps2 = coda_v8ps + moving radius 0.8 m.
# G0 = dev/vehmem2 reps 1 2 3 4 6 (reused, same tracker yaml). 1. SMOKE: PS2 r1 10_w4; stop if 'pair split: N of' has N = 0.
# 2. PS2 x5 on CODa dev 9 windows (seq 10 STEREO_TC=1). At the end sins rebuilt at paper-v2 and compared with bin_backup_paper_v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs; mkdir -p $L
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_pairsplit2.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins fetch -q origin && git -C sins checkout -q 1d90c75 || { echo "cannot checkout sins 1d90c75"; exit 1; }
BUILD > $L/build_pairsplit_1d90c75.log 2>&1 || { echo "$(date '+%d/%m %T') build 1d90c75 FAILED (see $L/build_pairsplit_1d90c75.log)"; restore; exit 1; }
echo "$(date '+%d/%m %T') PAIRSPLIT2 START sins $(git -C sins rev-parse --short HEAD), tracker md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12), detector md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-12)"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/pairsplit2; F="bash eval/scripts/final/run_final.sh"; export DRY=0 STEREO_TC=1
CR="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh"
arm() { local a=$1 k=$2; shift 2; P=coda_v8ps2
  PROF=$P TAG=$a REPS=$k NO=$N/coda/$a RES=eval/results/dev/pairsplit2/coda/$a CODA_RUN="$CR" $F coda ${@:-w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1}
  echo "$(date '+%d/%m %T') $a r$k done"; }
powerprofilesctl set performance
arm PS2 1 10_w4
C=$(grep -hoE 'pair split: [0-9]+ of [0-9]+ candidates cut \([0-9]+ objects seen, [0-9]+ skipped: no moving track\)' $N/coda/PS2/10_w4_r1/PS2_*_logs/det.log | tail -1)
echo "$(date '+%d/%m %T') smoke counter: ${C:-none}"
if ! echo "$C" | grep -qE 'pair split: [1-9]'; then echo "$(date '+%d/%m %T') EARLY STOP: pair split not reached"; powerprofilesctl set balanced; restore; echo stop > $L/pairsplit2.done; exit 0; fi
arm PS2 1; arm PS2 2; arm PS2 3; arm PS2 4; arm PS2 5
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') PAIRSPLIT2 RUNS DONE"
restore; echo done > $L/pairsplit2.done
