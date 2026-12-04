#!/bin/bash
# (resume-2 copy of chain_ablation_v2.sh: header below)
# L5 leave-one-out ABLATION on paper-v2 (user OK 01/12/2026 in the lab session; eval/COORDINATION.md L5). Same harness, gate,
# requeue, scoring and 3 reps as the finals (final_chain_v2.sh); one switch per arm vs the frozen v2 profiles; reported as
# paired differences vs S2 (bootstrap_claims). Outputs in NEW folders only: NAS derived/sins_ablation_v2/<arm>/<ds>,
# eval/results/ablation_v2/<arm>/<ds>. Profiles: eval/configs/sins/{coda,lab}_abl2_<arm> (make_cfg.py, installed in the container).
# Sensor arms by launch arguments only (run_final.sh CODA_RUN / LAB_ADAPTER / LAB_V2 knobs, run_coda.sh STEREO_ONLY):
#   O = LiDAR-only (no camera, no YOLO: "DBSCAN + KF" with SINS's tracker; run_coda_lidaronly.sh protocol), CODa all + lab
#   Z = ZED (front_camera) only, T = stereo pair only: CODa seqs 0 and 10 (the only ones with both cameras)
# Between arms: if bags/final_scratch/ablation.pause exists the chain waits (scoring jobs run only in those gaps).
cd /home/punk-opc/Desktop/jo_sim_sins
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_ablation_v2
[ "$(git -C sins describe --tags --exact-match 2>/dev/null)" = paper-v2 ] || { echo "sins is not at paper-v2: stop"; exit 1; }
F="bash eval/scripts/final/run_final.sh"; export DRY=0 REPS="1 2 3"
L=bags/final_scratch/logs; P=bags/final_scratch/ablation.pause
DEV="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"; NEW="2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3"; ZT="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5"
LABS="20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952"
LIDAR_ONLY="camera_names:=lidar_only_none enable_yolo11:=false enable_yolo26:=false yolo_leaf_method:=box enable_semantic_segmentation:=false raw_depth_transport:=raw"
CV=coda_vjsye2i2pcar1lccbma_v2; LV=lab_ucar1lccbma_v2
pause() { while [ -e $P ]; do sleep 60; done; }
R() { local arm=$1 ds=$2 prof=$3; shift 3; pause; echo "$(date '+%d/%m %T') arm $arm $ds start"
  TAG=A2$arm PROF=$prof NO=$N/$arm/$ds RES=eval/results/ablation_v2/$arm/$ds $F $ds "$@"
  echo "$(date '+%d/%m %T') arm $arm $ds done" | tee -a $L/ablation_v2.progress; }
# RESUME 2 (04/12): resume 1 ran S coda/coda_new and the coda_new arms; the coda dev arms L D A M, Z and T failed on their first
# window (empty coda0_w1 copy left by the 03/12 disk stop; removed) and the S coda requeue (4 flagged runs) failed with them.
# 1) S coda requeue only (no items: run_final then processes bags/final_scratch/coda/requeue.txt with S's tag and profile).
echo "$(date '+%d/%m %T') ABLATION V2 RESUME2"
R S coda coda_abl2_semdecay
for a in leafconn:L disocc:D anchor:A mergebus:M; do R ${a#*:} coda coda_abl2_${a%:*} $DEV; done
CODA_RUN="bash /home/ros/bags/replay/run_coda.sh" R Z coda $CV $ZT
CODA_RUN="STEREO=1 STEREO_ONLY=1 bash /home/ros/bags/replay/run_coda.sh" R T coda $CV $ZT
echo "$(date '+%d/%m %T') ABLATION V2 ALL DONE" | tee $L/ablation_v2.done
