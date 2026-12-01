#!/bin/bash
# KITTI real-time (1/12 night): flat ground grid. 1) equivalence check (KITTI 0018, CODa 2_w1), 2) timing on 0018/0020.
# Accuracy scored by the harness but sealed (not looked at). Laptop, 1 rep.
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_kitti_rt_probe; S=eval/results/kitti_rt_probe/SEALED_accuracy
DRY=0 TAG=KGV REPS=1 PROF=kitti_tracking_v2gv NO=$N/gv RES=$S/gv bash eval/scripts/final/run_final.sh kitti 0018
DRY=0 TAG=CGV REPS=1 PROF=coda_v2gv NO=$N/coda_gv RES=$S/coda_gv bash eval/scripts/final/run_final.sh coda_new 2_w1
for v in v2gft v2pbjgft; do
  DRY=0 TAG=K${v} REPS=1 PROF=kitti_tracking_$v NO=$N/$v RES=$S/$v bash eval/scripts/final/run_final.sh kitti 0018 0020
done
echo "$(date +%T) ALL DONE"
