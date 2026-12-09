#!/bin/bash
# CHAIN FASTDBSCAN KITTI verify (V3 point 6, laptop request 9/12, user OK "Sì, lancia" in the lab session). sins v3-fastdbscan
# f4933ac (220a266 lineage + f82f5d4 switches, all off by default). Profile kitti_v3dbv (sins/cfg, untracked) = kitti_tracking_v2
# (no point budget) + dbscan_csr_threads 4 + dbscan_csr_verify true: every DBSCAN call runs reference and fast path, returns the
# reference, logs mismatches + mean ms per call. 21 KITTI tracking seqs x1. Identity check only, no scoring. Then paper-v2 restore
# with the node check against bags/final_scratch/bin_backup_paper_v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_dbv.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins checkout -q f4933ac && BUILD > $L/build_v3dbv_f4933ac.log 2>&1 || { echo "build f4933ac FAILED"; restore; exit 1; }
echo "$(date '+%d/%m %T') FASTDBSCAN KITTI START (sins $(git -C sins rev-parse --short HEAD), detector md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-8))"
powerprofilesctl set performance
SANITY_NOYOLO=1 DRY=0 TAG=DBV REPS=1 PROF=kitti_v3dbv NO=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/fastdbscan/kitti \
  RES=eval/results/dev/fastdbscan/kitti bash eval/scripts/final/run_final.sh kitti $(seq -f '%04g' 0 20)
rc=$?
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') FASTDBSCAN KITTI RUNS END rc=$rc"
restore; echo done > $L/fastdbscan.done
