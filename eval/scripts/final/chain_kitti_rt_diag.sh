#!/bin/bash
# KITTI real-time diagnosis (1/12 night): per-pass preprocessing timing, paper-v2 vs budget+leaf-jump, on 0018 and 0020. Laptop, 1 rep.
# Accuracy is scored by the harness but NOT looked at (KITTI is unseen; sealed until the dev A/B).
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_kitti_rt_probe
for v in v2t v2pbjt; do
  DRY=0 TAG=KD${v} REPS=1 PROF=kitti_tracking_$v NO=$N/diag_$v RES=eval/results/kitti_rt_probe/SEALED_accuracy/diag_$v \
    bash eval/scripts/final/run_final.sh kitti 0018 0020
done
echo "$(date +%T) ALL DONE"
