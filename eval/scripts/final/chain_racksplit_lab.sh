#!/bin/bash
# CHAIN RACKSPLIT (17/12; user OK typed in the lab session, request from the LOQ session, COORDINATION row RS).
# sins v7-rackslice a7ea8dd (on top of f38910f, detector-only change): rack_split_min_width (default 0 = off) cuts a
# bicycle/motorbike object wider than one bike across its width at a point-profile valley. R = coda_v7rs = coda_v4slg + 0.9 m.
# G0 = dev/vehmem2 reps 1 2 3 4 6 (reused, same tracker yaml). 1. SMOKE: R r1 16_w1; stop if 'rack split: N of' has N = 0.
# 2. R x5 on CODa dev 9 windows (seq 10 STEREO_TC=1). At the end sins rebuilt at paper-v2 and compared with bin_backup_paper_v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs; mkdir -p $L
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_racksplit.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins fetch -q origin && git -C sins checkout -q a7ea8dd || { echo "cannot checkout sins a7ea8dd"; exit 1; }
BUILD > $L/build_racksplit_a7ea8dd.log 2>&1 || { echo "$(date '+%d/%m %T') build a7ea8dd FAILED (see $L/build_racksplit_a7ea8dd.log)"; restore; exit 1; }
echo "$(date '+%d/%m %T') RACKSPLIT START sins $(git -C sins rev-parse --short HEAD), tracker md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12), detector md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-12)"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/racksplit; F="bash eval/scripts/final/run_final.sh"; export DRY=0 STEREO_TC=1
CR="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh"
arm() { local a=$1 k=$2; shift 2; P=coda_v7rs
  PROF=$P TAG=$a REPS=$k NO=$N/coda/$a RES=eval/results/dev/racksplit/coda/$a CODA_RUN="$CR" $F coda ${@:-w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1}
  echo "$(date '+%d/%m %T') $a r$k done"; }
powerprofilesctl set performance
arm R 1 16_w1
C=$(grep -hoE 'rack split: [0-9]+ of [0-9]+ rack-class objects cut into [0-9]+ parts' $N/coda/R/16_w1_r1/R_*_logs/det.log | tail -1)
echo "$(date '+%d/%m %T') smoke counter: ${C:-none}"
if ! echo "$C" | grep -qE 'rack split: [1-9]'; then echo "$(date '+%d/%m %T') EARLY STOP: rack split not reached"; powerprofilesctl set balanced; restore; echo stop > $L/racksplit.done; exit 0; fi
arm R 1; arm R 2; arm R 3; arm R 4; arm R 5
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') RACKSPLIT RUNS DONE"
restore; echo done > $L/racksplit.done
