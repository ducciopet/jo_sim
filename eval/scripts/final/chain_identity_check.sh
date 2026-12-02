#!/bin/bash
# Identity check (user OK 2/12, laptop): sins f82f5d4 with every new switch off vs paper-v2 220a266 binary.
# CODa 0_w1 (densest window), paper-v2 profile, 2 runs per binary; records /sins/lidar/processed (DBSCAN input).
set -x
cd ~/Desktop/jo_sim_sins
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_kitti_rt_probe/identity; S=eval/results/kitti_rt_probe/identity
L=/home/ros/local_install/sins/lib/sins
CR="MORE_TOPICS=/sins/lidar/processed STEREO=1 bash /home/ros/bags/replay/run_coda.sh"
echo "$(date +%T) A paper-v2 binary"; docker exec -u ros jo_sim_sins bash -c "cd $L && cp preprocessing_node.paper_v2_220a266 preprocessing_node && md5sum preprocessing_node"
CODA_RUN="$CR" DRY=0 TAG=IDA REPS=2 PROF=coda_vjsye2i2pcar1lccbma_v2 NO=$N/A RES=$S/A bash eval/scripts/final/run_final.sh coda 0_w1
echo "$(date +%T) B f82f5d4 binary, switches off"; docker exec -u ros jo_sim_sins bash -c "cd $L && cp preprocessing_node.kitti_rt_f82f5d4 preprocessing_node && md5sum preprocessing_node"
CODA_RUN="$CR" DRY=0 TAG=IDB REPS=2 PROF=coda_vjsye2i2pcar1lccbma_v2 NO=$N/B RES=$S/B bash eval/scripts/final/run_final.sh coda 0_w1
docker exec -u ros jo_sim_sins bash -c "cd $L && cp preprocessing_node.paper_v2_220a266 preprocessing_node && md5sum preprocessing_node"
echo "$(date +%T) ALL DONE (paper-v2 binary restored)"
