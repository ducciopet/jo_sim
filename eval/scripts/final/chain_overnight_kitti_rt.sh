#!/bin/bash
# Overnight 1-2/12 (user OK): 1) latency of the KITTI real-time variant on all 21 seqs; 2) over-budget counts (20000 points)
# on every other dataset; 3) paper-v2 laptop latency on the 13 KITTI seqs not measured yet, with the paper-v2 binary
# restored. KITTI accuracy is scored by the harness but SEALED (not looked at). Laptop, 1 rep, same gate.
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_kitti_rt_probe; S=eval/results/kitti_rt_probe/SEALED_accuracy
K21="0000 0001 0002 0003 0004 0005 0006 0007 0008 0009 0010 0011 0012 0013 0014 0015 0016 0017 0018 0019 0020"
echo "$(date +%T) 1. KITTI 21 with v2pbjgft"
DRY=0 TAG=KRT REPS=1 PROF=kitti_tracking_v2pbjgft NO=$N/full21_v2pbjgft RES=$S/full21_v2pbjgft bash eval/scripts/final/run_final.sh kitti $K21
echo "$(date +%T) 2. counts"
DRY=0 TAG=CNT REPS=1 PROF=coda_v2cnt NO=$N/cnt_coda RES=$S/cnt_coda bash eval/scripts/final/run_final.sh coda 0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1 11_w1 11_w2 11_w3 12_w1 12_w2 12_w3 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3
DRY=0 TAG=CNT REPS=1 PROF=doals_v2cnt NO=$N/cnt_doals RES=$S/cnt_doals bash eval/scripts/final/run_final.sh doals hauptgebaeude_1 hauptgebaeude_2 niederdorf_1 niederdorf_2 station_1 station_2 shopville_1 shopville_2
DRY=0 TAG=CNT REPS=1 PROF=jrdb_v2cnt NO=$N/cnt_jrdb RES=$S/cnt_jrdb bash eval/scripts/final/run_final.sh jrdb forbes huangb packard2 tressider2 clark0 clark1
DRY=0 TAG=CNT REPS=1 PROF=lab_v2cnt NO=$N/cnt_lab RES=$S/cnt_lab bash eval/scripts/final/run_final.sh lab 20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952
echo "$(date +%T) 3. paper-v2 binary restored; KITTI paper-v2 latency on the 13 remaining seqs"
docker exec -u ros jo_sim_sins bash -c 'cd /home/ros/local_install/sins/lib/sins && cp preprocessing_node preprocessing_node.kitti_rt_f82f5d4 && cp preprocessing_node.paper_v2_220a266 preprocessing_node'
DRY=0 TAG=LT2 REPS=1 PROF=kitti_tracking_v2 NO=/mnt/nas-imperatore/datasets_SINS/derived/sins_latency_laptop/kitti RES=eval/results/latency_laptop/kitti \
  bash eval/scripts/final/run_final.sh kitti 0000 0001 0002 0003 0005 0010 0011 0012 0013 0014 0015 0016 0017
echo "$(date +%T) ALL DONE"
