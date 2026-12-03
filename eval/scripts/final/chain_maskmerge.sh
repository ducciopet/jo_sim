#!/bin/bash
# CHAIN MASKMERGE (detection-first step 1; NOT launched without the user's OK in the laptop session for the day).
# sins det-maskmerge da69a71: yolo_leaf_mask_merge (default off). Binary swapped in for the chain, paper-v2 restored at the end.
# Arms: B0m = paper-v2 CODa profile on the new binary (switch off: identity sanity vs the 12-replica noise floor),
#       MM  = + yolo_leaf_mask_merge. CODa dev 9 windows; B0m x1, MM x3.
# Gate (PLAN_detection_v3.md): det_quality vs eval/results/dev/detq/fovexit/noise_floor.json; then e3 rule (19/27, no veto) only if it passes.
set -u
cd ~/Desktop/jo_sim_sins
L=/home/ros/local_install/sins/lib/sins; S=/home/ros/local_install/sins/share/sins/cfg
docker exec jo_sim_sins bash -c "cp -p $L/preprocessing_node.maskmerge_da69a71 /home/ros/build/sins/preprocessing_node"
docker cp sins/cfg/coda_v2mm jo_sim_sins:$S/ 2>/dev/null || true
echo "$(date '+%d/%m %T') MASKMERGE START preproc md5 $(docker exec jo_sim_sins md5sum -b /home/ros/build/sins/preprocessing_node | cut -c1-12)"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/maskmerge; F="bash eval/scripts/final/run_final.sh"; export DRY=0
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"
coda() { case $1 in B0m) P=coda_vjsye2i2pcar1lccbma_v2 ;; MM) P=coda_v2mm ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/coda/$1 RES=eval/results/dev/maskmerge/coda/$1 $F coda $W; }
coda MM 1; coda B0m 1; coda MM 2; coda MM 3
docker exec jo_sim_sins bash -c "cp -p $L/preprocessing_node.paper_v2_220a266 /home/ros/build/sins/preprocessing_node"
echo "$(date '+%d/%m %T') MASKMERGE DONE, paper-v2 preprocessing restored $(docker exec jo_sim_sins md5sum -b /home/ros/build/sins/preprocessing_node | cut -c1-12)"
