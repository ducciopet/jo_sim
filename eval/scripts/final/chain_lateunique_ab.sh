#!/bin/bash
# CHAIN LATEUNIQUE (V4, 08/12, lab PC, user OK "Sì, lancia" in the lab session). sins v3-lateunique 13fb23d (618e6da lineage +
# dbscan_csr fast path, default off + fusion_late_leaves_unique_track, default off). Arms: B0 = paper-v2 profile with the new
# binary (switches off; the EXITCLASS B0 runs are not reused: the detector binary differs), LU = coda_v3lu / lab_v3lu (= v2 +
# fusion_late_leaves_motion_comp + fusion_late_leaves_unique_track, only those 2 lines differ). CODa dev 9 windows x3 alternated
# (decision: e3 sign test 19/27 + no seq veto, as EXITCLASS), then lab 6 seqs x3 (no-regression check). run_final.sh harness.
# Early stop: after LU rep 1 on CODa, if no run logs a compensated late leaf, stop (mechanism not reached).
# At the end sins is rebuilt at paper-v2 and every node compared with bags/final_scratch/bin_backup_paper_v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_lu.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins checkout -q 13fb23d && BUILD > $L/build_v3lu_13fb23d.log 2>&1 || { echo "build 13fb23d FAILED"; restore; exit 1; }
echo "$(date '+%d/%m %T') LATEUNIQUE START (sins $(git -C sins rev-parse --short HEAD), detector md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-8), tracker md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-8))"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/lateunique; F="bash eval/scripts/final/run_final.sh"; export DRY=0
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"; LS="20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952"
coda() { case $1 in B0) P=coda_vjsye2i2pcar1lccbma_v2 ;; LU) P=coda_v3lu ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/coda/$1 RES=eval/results/dev/lateunique/coda/$1 $F coda $W; }
lab() { case $1 in B0) P=lab_ucar1lccbma_v2 ;; LU) P=lab_v3lu ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/lab/$1 RES=eval/results/dev/lateunique/lab/$1 $F lab $LS; }
comp() { for f in $N/coda/LU/*_r1/LU_*_logs/det.log; do grep -o 'motion-compensated: [0-9]*' $f | awk '{print $2}' | sort -n | tail -1; done | awk '{s+=$1} END {print s+0}'; }
powerprofilesctl set performance
coda B0 1; coda LU 1
C=$(comp); echo "$(date '+%d/%m %T') LU rep 1 compensated late leaves (sum of per-run totals): $C"
if [ "$C" = 0 ]; then echo "$(date '+%d/%m %T') EARLY STOP: 0 compensated on CODa dev rep 1"; powerprofilesctl set balanced; restore; echo stop > $L/lateunique.done; exit 0; fi
coda LU 2; coda B0 2; coda B0 3; coda LU 3
echo "$(date '+%d/%m %T') LATEUNIQUE CODA DONE"
lab B0 1; lab LU 1; lab LU 2; lab B0 2; lab B0 3; lab LU 3
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') LATEUNIQUE RUNS DONE"
restore; echo done > $L/lateunique.done
