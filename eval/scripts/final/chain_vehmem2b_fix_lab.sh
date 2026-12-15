#!/bin/bash
# VM2b fix-up (15/12, lab PC; user OK typed in the lab session: "Sì, in coda"). VM r5 10_w4 failed run_sanity at 15:15 (YOLO 134-140
# msgs / 369 scans, foreign CPU load 146%), so run_final stopped and VM r5 10_w5 / 16_w1 were not run. This waits for vehmem2b.done,
# moves the failed run (not deleted) to bags/final_scratch/vm2b_failed_sanity/, rebuilds c9bc2c7, checks the tracker md5
# 5e382308890b, reruns VM r5 on 10_w4 10_w5 16_w1 into the same NAS folder, then restores paper-v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs
until [ -e $L/vehmem2b.done ]; do sleep 60; done
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_vehmem2bfix.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
mkdir -p bags/final_scratch/vm2b_failed_sanity
for d in bags/final_scratch/coda/VMr5_v2_coda10_w4 bags/final_scratch/coda/VMr5_v2_coda10_w4_logs; do [ -e $d ] && mv $d bags/final_scratch/vm2b_failed_sanity/; done
git -C sins checkout -q c9bc2c7 || { echo "cannot checkout sins c9bc2c7"; exit 1; }
BUILD > $L/build_vehmem2bfix_c9bc2c7.log 2>&1 || { echo "$(date '+%d/%m %T') build c9bc2c7 FAILED"; restore; exit 1; }
M=$(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12)
[ "$M" = 5e382308890b ] || { echo "$(date '+%d/%m %T') tracker md5 $M differs: stop"; restore; exit 1; }
echo "$(date '+%d/%m %T') VEHMEM2b FIX START tracker md5 $M"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/vehmem2; export DRY=0 STEREO_TC=1
powerprofilesctl set performance
PROF=coda_v5vm TAG=VM REPS=5 NO=$N/coda/VM RES=eval/results/dev/vehmem2/coda/VM CODA_RUN="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
  bash eval/scripts/final/run_final.sh coda 10_w4 10_w5 16_w1
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') VEHMEM2b FIX RUNS DONE"
restore; echo done > $L/vehmem2bfix.done
