#!/bin/bash
# KITTI real-time probe (1/12): kitti_tracking_v2pb (point budget 20000) on 0020 and 0018, one rep, laptop, same harness/gate.
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived
DRY=0 TAG=KPBJ REPS=1 PROF=kitti_tracking_v2pbj NO=$N/sins_kitti_rt_probe/kitti_pbj RES=eval/results/kitti_rt_probe/kitti_pbj \
  bash eval/scripts/final/run_final.sh kitti 0018 0020 0007
echo "$(date +%T) ALL DONE"
