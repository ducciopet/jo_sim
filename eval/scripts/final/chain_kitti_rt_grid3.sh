#!/bin/bash
# Fast ground-grid traversal (1/12 night): equivalence (KITTI 0018, CODa 2_w1), then latency of the variants on 0018/0020. Sealed accuracy.
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_kitti_rt_probe; S=eval/results/kitti_rt_probe/SEALED_accuracy
DRY=0 TAG=KGV3 REPS=1 PROF=kitti_tracking_v2gv NO=$N/gv3 RES=$S/gv3 bash eval/scripts/final/run_final.sh kitti 0018
DRY=0 TAG=CGV3 REPS=1 PROF=coda_v2gv NO=$N/coda_gv3 RES=$S/coda_gv3 bash eval/scripts/final/run_final.sh coda_new 2_w1
for v in v2gft v2b25jgft v2pbjgft; do
  DRY=0 TAG=K3${v} REPS=1 PROF=kitti_tracking_$v NO=$N/f3_$v RES=$S/f3_$v bash eval/scripts/final/run_final.sh kitti 0018 0020
done
echo "$(date +%T) ALL DONE"
