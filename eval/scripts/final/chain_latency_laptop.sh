#!/bin/bash
# Laptop latency campaign (30/11, user: ALL latency tests on the user's RTX 4060 laptop; paper-v2 binary 220a266 + _v2 cfgs,
# md5 verified; runners = lab PC bags/replay copy, claude_handoff/replay_lab). One rep per item, same gate and manifest as the finals.
# Outputs NAS derived/sins_latency_laptop/<ds>, scores eval/results/latency_laptop/<ds>. Never touches sins_final*.
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived
run() { local ds=$1 prof=$2; shift 2
  DRY=0 TAG=LT2 REPS=1 PROF=$prof NO=$N/sins_latency_laptop/$ds RES=eval/results/latency_laptop/$ds \
    bash eval/scripts/final/run_final.sh $ds "$@"; }
echo "$(date +%T) start"
run coda_new coda_vjsye2i2pcar1lccbma_v2 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3; echo "$(date +%T) coda_new done"
run kitti kitti_tracking_v2 0018 0009 0008 0004 0007 0019 0020 0006; echo "$(date +%T) kitti done"
run lab lab_ucar1lccbma_v2 20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952; echo "$(date +%T) lab done"
echo "$(date +%T) ALL DONE"
