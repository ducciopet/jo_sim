#!/bin/bash
# CHAIN RETROFUSION_SF (V6 relaunch, prepared 9/12 after the first attempt was starved by FIDO load). NEEDS a new user OK typed
# in the session of the machine that runs it. sins v3-retrofusion 16bf8c0 (fusion_retro_leaves + leaf-sync stall fix). Arms: B0 = paper-v2
# profile on this binary, RF = coda_v3rfsf / lab_v3rfsf; BOTH arms carry the stall fix (yolo_mask_reliable + yolo_leaf_sync_own_mask): B0 = coda_v2sf / lab_v2sf, RF differs only by fusion_retro_leaves: true. CODa dev 9
# windows x3 alternated (e3 sign test 19/27 + no seq veto), then lab 6 seqs x3 (no-regression). run_final.sh harness.
# Early stop: after RF rep 1 on CODa, if no run logs a retro split, stop (mechanism not reached).
# At the end sins is rebuilt at paper-v2 and every node compared with bags/final_scratch/bin_backup_paper_v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_rfsf.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins checkout -q 16bf8c0 && BUILD > $L/build_v3rfsf_16bf8c0.log 2>&1 || { echo "build 16bf8c0 FAILED"; restore; exit 1; }
echo "$(date '+%d/%m %T') RETROFUSION_SF START (sins $(git -C sins rev-parse --short HEAD), detector md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-8), tracker md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-8))"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/retrofusion_sf; F="bash eval/scripts/final/run_final.sh"; export DRY=0
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"; LS="20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952"
coda() { case $1 in B0) P=coda_v2sf ;; RF) P=coda_v3rfsf ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/coda/$1 RES=eval/results/dev/retrofusion_sf/coda/$1 $F coda $W; }
lab() { case $1 in B0) P=lab_v2sf ;; RF) P=lab_v3rfsf ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/lab/$1 RES=eval/results/dev/retrofusion_sf/lab/$1 $F lab $LS; }
comp() { for f in $N/coda/RF/*_r1/RF_*_logs/det.log; do grep -oE 'seeded leaves, [0-9]+ clusters split' $f | awk '{print $3}' | sort -n | tail -1; done | awk '{s+=$1} END {print s+0}'; }
powerprofilesctl set performance
coda B0 1; coda RF 1
C=$(comp); echo "$(date '+%d/%m %T') RF rep 1 retro splits (sum of per-run totals): $C"
if [ "$C" = 0 ]; then echo "$(date '+%d/%m %T') EARLY STOP: 0 retro splits on CODa dev rep 1"; powerprofilesctl set balanced; restore; echo stop > $L/retrofusion_sf.done; exit 0; fi
coda RF 2; coda B0 2; coda B0 3; coda RF 3
echo "$(date '+%d/%m %T') RETROFUSION_SF CODA DONE"
lab B0 1; lab RF 1; lab RF 2; lab B0 2; lab B0 3; lab RF 3
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') RETROFUSION_SF RUNS DONE"
restore; echo done > $L/retrofusion_sf.done
