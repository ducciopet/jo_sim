#!/bin/bash
# KITTI crop test (29/11, user ok): kitti_tracking_v2c30 (LiDAR crop 45 -> 30 m) vs kitti_tracking_v2, paper-v2 binary.
# 7 dense seqs alternated x3 (V1 C1 C2 V2 V3 C3), the other 14 seqs x1 crop only (compared against the v2 final r1).
# Harness, gate, manifests, requeue: run_final.sh unchanged. Scored at 40 m by run_final; 25 m rescore afterwards.
cd /home/punk-opc/Desktop/jo_sim_sins
[ "$(git -C sins describe --tags --exact-match 2>/dev/null)" = paper-v2 ] || { echo "sins is not at paper-v2: stop"; exit 1; }
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final_v2/dev/c30; F="bash eval/scripts/final/run_final.sh"; export DRY=0
D="0018 0009 0008 0004 0007 0019 0020"; REST="0000 0001 0002 0003 0005 0006 0010 0011 0012 0013 0014 0015 0016 0017"
V() { REPS=$1 PROF=kitti_tracking_v2 TAG=KV NO=$N/V RES=eval/results/dev/c30/V $F kitti $D; }
C() { REPS=$1 PROF=kitti_tracking_v2c30 TAG=KC NO=$N/C RES=eval/results/dev/c30/C $F kitti $2; }
echo "$(date '+%d/%m %T') C30 START"
V 1; C 1 "$D"; C 2 "$D"; V 2; V 3; C 3 "$D"
C 1 "$REST"
echo "$(date '+%d/%m %T') C30 DONE" | tee bags/final_scratch/logs/c30.done
