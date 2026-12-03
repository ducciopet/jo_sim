#!/bin/bash
# CHAIN LATELEAF (detection-first step 1b; user OK 3/12 in the laptop session: "scrivi il passo 1 corretto e lancialo dopo").
# Waits for CHAIN MASKMERGE to end, builds sins det-maskmerge f137a30 (yolo_leaf_mask_merge + fusion_late_leaves_static_check,
# both default off), runs CODa dev: MM2 (both on) x3 + LS (static check only) x1, then restores the paper-v2 binaries.
set -u
cd ~/Desktop/jo_sim_sins
while pgrep -f "[c]hain_maskmerge.sh" >/dev/null; do sleep 60; done
L=/home/ros/local_install/sins/lib/sins; B=/home/ros/build/sins
restore() { docker exec jo_sim_sins bash -c "cp -p $L/preprocessing_node.paper_v2_220a266 $B/preprocessing_node && cp -p $L/dbscan_detector_node.paper_v2_backup $B/dbscan_detector_node && md5sum $B/preprocessing_node $B/dbscan_detector_node $B/tracker_node"; }
echo "$(date '+%d/%m %T') LATELEAF BUILD sins $(git -C sins rev-parse --short HEAD)"
docker exec jo_sim_sins bash -c 'source /opt/ros/jazzy/setup.bash && cd /home/ros && colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda 2>&1 | grep -E "error|Finished|Failed"' | tee bags/final_scratch/logs/lateleaf_build.log
grep -q "Finished" bags/final_scratch/logs/lateleaf_build.log && ! grep -q "error" bags/final_scratch/logs/lateleaf_build.log || { echo "FAILED build"; restore; exit 1; }
docker exec jo_sim_sins bash -c "cp -p $B/preprocessing_node $L/preprocessing_node.lateleaf_f137a30 && cp -p $B/dbscan_detector_node $L/dbscan_detector_node.lateleaf_f137a30"
for p in coda_v2mm2 coda_v2ls; do docker cp sins/cfg/$p jo_sim_sins:/home/ros/local_install/sins/share/sins/cfg/ 2>/dev/null || true; done
echo "$(date '+%d/%m %T') LATELEAF START md5 $(docker exec jo_sim_sins md5sum $B/preprocessing_node $B/dbscan_detector_node | cut -c1-12 | tr '\n' ' ')"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/lateleaf; F="bash eval/scripts/final/run_final.sh"; export DRY=0
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"
coda() { case $1 in MM2) P=coda_v2mm2 ;; LS) P=coda_v2ls ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/coda/$1 RES=eval/results/dev/lateleaf/coda/$1 $F coda $W; }
coda MM2 1; coda LS 1; coda MM2 2; coda MM2 3
restore
echo "$(date '+%d/%m %T') LATELEAF DONE, paper-v2 binaries restored"
