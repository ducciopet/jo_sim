#!/bin/bash
# VB fix-up (14/12, lab PC; user OK typed in the lab session): G0 rep 1 of chain_vehbox_lab.sh stopped after w1. Stale
# G0_v2_coda<w>.done markers from 18/11 made run_coda skip the run, and make_manifest then failed on the missing bag. The stale
# G0*/SA* markers were moved to bags/final_scratch/stale_done_18nov at 19:19, so SA r1 onward runs normally. This script completes
# G0 r1 on the 8 missing windows with the same binary (sins fa7e229) and profile (coda_v4slg). It runs after the VM chain
# (waits for vehmem.done) and then restores paper-v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs
while [ ! -e $L/vehmem.done ]; do sleep 60; done
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_vbfix.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins checkout -q fa7e229 || { echo "cannot checkout sins fa7e229"; exit 1; }
BUILD > $L/build_vbfix_fa7e229.log 2>&1 || { echo "build fa7e229 FAILED"; restore; exit 1; }
tr=$(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12); de=$(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-12)
echo "$(date '+%d/%m %T') VBFIX START sins $(git -C sins rev-parse --short HEAD), detector md5 $de, tracker md5 $tr (VB: e10c9694f333 / 1fe4abe98a75)"
[ "$tr" = 1fe4abe98a75 ] && [ "$de" = e10c9694f333 ] || { echo "md5 differs from the VB runs: stop"; restore; exit 1; }
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/vehbox; export DRY=0 STEREO_TC=1
powerprofilesctl set performance
PROF=coda_v4slg TAG=G0 REPS=1 NO=$N/coda/G0 RES=eval/results/dev/vehbox/coda/G0 CODA_RUN="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
  bash eval/scripts/final/run_final.sh coda w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') VBFIX G0 r1 done"
restore; echo done > $L/vbfix.done
