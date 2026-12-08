#!/bin/bash
# EXITCLASS lab part, restart (08/12, user "riparti" in the lab session). The first chain (chain_exitclass_ab.sh) completed CODa dev
# (B0/XC x3) but every lab run stopped at 1942: run_sanity counted 5 tf2_buffer "[ERROR] Do not call canTransform ... with a
# timeout" lines, present in every paper-v2 lab final too (now not counted, run_sanity.py 08/12). The 6 stopped runs are kept in
# bags/final_scratch/lab_xc_failed_sanity/ (not used); the lab is rerun in full with the same order, then paper-v2 is restored.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_xc2.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins checkout -q 618e6da && BUILD > $L/build_v3xc_618e6da_2.log 2>&1 || { echo "build 618e6da FAILED"; exit 1; }
[ "$(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-8)" = 1fe4abe9 ] || { echo "tracker md5 differs from the CODa runs: stop"; restore; exit 1; }
echo "$(date '+%d/%m %T') EXITCLASS LAB START (sins $(git -C sins rev-parse --short HEAD), tracker 1fe4abe9 as the CODa runs)"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/exitclass; F="bash eval/scripts/final/run_final.sh"; export DRY=0
LS="20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952"
lab() { case $1 in B0) P=lab_ucar1lccbma_v2 ;; XC) P=lab_v3xc ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/lab/$1 RES=eval/results/dev/exitclass/lab/$1 $F lab $LS; }
powerprofilesctl set performance
lab B0 1; lab XC 1; lab XC 2; lab B0 2; lab B0 3; lab XC 3
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') EXITCLASS LAB RUNS DONE"
restore; echo done > $L/exitclass_lab.done
