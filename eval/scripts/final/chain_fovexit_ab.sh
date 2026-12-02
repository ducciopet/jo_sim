#!/bin/bash
# CHAIN FOVEXIT (2/12, laptop, user OK in this session: "Procedi con le due proposte e indaga quale funziona meglio, deve
# funzionare anche per i pedoni"). sins fovexit-fix (f82f5d4 + track_edge_motion + track_footprint_assoc_margin, both default off).
# Arms: B0 = paper-v2 profile, EM = A (edge motion), FP = B (footprint association outside FOV, margin 0.15), EF = A+B.
# 1) KITTI diagnosis, GT-free (NOSCORE=1, accuracy never computed): 0001 0009 0011 0015 0019, survival after FOV exit by class.
# 2) CODa dev x3 alternated (decision: sign test 19/27 + no seq veto, as NW/RQ). 3) lab 6 seqs x3 (no-regression check only).
cd ~/Desktop/jo_sim_sins
echo "$(date '+%d/%m %T') FOVEXIT START tracker md5 $(docker exec jo_sim_sins md5sum -b /home/ros/local_install/sins/lib/sins/tracker_node | cut -c1-12) sins $(git -C sins rev-parse --short HEAD)"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/fovexit; F="bash eval/scripts/final/run_final.sh"; export DRY=0
D=eval/diagnostics/kitti_fov_exit/ab; mkdir -p $D bags/kfov2; cp eval/analysis/kitti_fov_exit/fovexit_all.py bags/kfov2/
kit() { case $1 in K0) P=kitti_tracking_v2 ;; KEM) P=kitti_tracking_v2em ;; KFP) P=kitti_tracking_v2fp ;; KEF) P=kitti_tracking_v2emfp ;; esac
  for s in 0001 0009 0011 0015 0019; do
    NOSCORE=1 PROF=$P TAG=$1 REPS=1 NO=$N/kitti/$1 RES=bags/final_scratch/noscore $F kitti $s
    rsync -a $N/kitti/$1/${s}_r1/$1_v2_kitti_$s bags/kfov2/ && docker exec -u ros jo_sim_sins bash -c "source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash; cd /home/ros/bags/kfov2 && python3 fovexit_all.py $1_v2_kitti_$s" > $D/$1_$s.json 2>$D/$1_$s.err
    rm -rf "bags/kfov2/${1:?}_v2_kitti_${s:?}"
  done; }
for a in K0 KEM KFP KEF; do kit $a; done
echo "$(date '+%d/%m %T') FOVEXIT KITTI DONE"
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"; L="20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952"
coda() { case $1 in B0) P=coda_vjsye2i2pcar1lccbma_v2 ;; EM) P=coda_v2em ;; FP) P=coda_v2fp ;; EF) P=coda_v2emfp ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/coda/$1 RES=eval/results/dev/fovexit/coda/$1 $F coda $W; }
lab() { case $1 in B0) P=lab_ucar1lccbma_v2 ;; EM) P=lab_v2em ;; FP) P=lab_v2fp ;; EF) P=lab_v2emfp ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/lab/$1 RES=eval/results/dev/fovexit/lab/$1 $F lab $L; }
coda B0 1; coda EM 1; coda FP 1; coda EF 1
coda EF 2; coda FP 2; coda EM 2; coda B0 2
coda EM 3; coda B0 3; coda EF 3; coda FP 3
echo "$(date '+%d/%m %T') FOVEXIT CODA DONE"
lab B0 1; lab EM 1; lab FP 1; lab EF 1; lab EF 2; lab FP 2; lab EM 2; lab B0 2; lab EM 3; lab B0 3; lab EF 3; lab FP 3
echo "$(date '+%d/%m %T') FOVEXIT DONE"
