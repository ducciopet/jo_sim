#!/bin/bash
# Ground-grid sub-timing (1/12 night): KITTI 0018 with paper-v2 + pass timing (kitti_tracking_v2t), CODa 2_w1 (coda_v2gv). Sealed accuracy.
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_kitti_rt_probe; S=eval/results/kitti_rt_probe/SEALED_accuracy
DRY=0 TAG=KGT REPS=1 PROF=kitti_tracking_v2t NO=$N/grid_v2t RES=$S/grid_v2t bash eval/scripts/final/run_final.sh kitti 0018
DRY=0 TAG=CGT REPS=1 PROF=coda_v2gv NO=$N/grid_coda RES=$S/grid_coda bash eval/scripts/final/run_final.sh coda_new 2_w1
echo "$(date +%T) ALL DONE"
