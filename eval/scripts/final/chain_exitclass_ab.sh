#!/bin/bash
# CHAIN EXITCLASS (7/12, lab PC, user OK in the lab session). v3 candidate point 3 "exit class heir": sins v3-exitclass 618e6da
# (= f82f5d4 paper-v2-krt + track_exit_class_heir_dist/age, default off). Arms: B0 = paper-v2 profile with the new binary (switch
# off), XC = coda_v3xc / lab_v3xc (+ dist 1.0 m, age 2.0 s). CODa dev 9 windows x3 alternated (decision: e3 sign test 19/27 + no
# seq veto, as NW/RQ/FOVEXIT), then lab 6 seqs x3 (no-regression check only). run_final.sh harness, quiet gate.
# Early stop: after XC rep 1 on CODa, if no run logs any heir ("exit class heirs: N" all 0), stop (mechanism not reached).
# paper-v2 binaries backed up in bags/final_scratch/bin_backup_paper_v2 (md5 listed in the log); at the end sins is rebuilt at
# paper-v2 and the md5 of every node checked against the backup.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_paper_v2
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_xc.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ "$(git -C sins rev-parse --short=7 HEAD)" = 618e6da ] || { echo "sins is not at 618e6da: stop"; exit 1; }
echo "$(date '+%d/%m %T') EXITCLASS START tracker md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12)"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/exitclass; F="bash eval/scripts/final/run_final.sh"; export DRY=0
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"; LS="20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952"
coda() { case $1 in B0) P=coda_vjsye2i2pcar1lccbma_v2 ;; XC) P=coda_v3xc ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/coda/$1 RES=eval/results/dev/exitclass/coda/$1 $F coda $W; }
lab() { case $1 in B0) P=lab_ucar1lccbma_v2 ;; XC) P=lab_v3xc ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/lab/$1 RES=eval/results/dev/exitclass/lab/$1 $F lab $LS; }
heirs() { for f in $N/coda/XC/*_r1/XC_*_logs/det.log; do grep -o 'exit class heirs: [0-9]*' $f | awk '{print $4}' | sort -n | tail -1; done | awk '{s+=$1} END {print s+0}'; }
powerprofilesctl set performance
coda B0 1; coda XC 1
H=$(heirs); echo "$(date '+%d/%m %T') XC rep 1 heirs (sum of per-run totals): $H"
if [ "$H" = 0 ]; then echo "$(date '+%d/%m %T') EARLY STOP: 0 heirs on CODa dev rep 1"; powerprofilesctl set balanced; restore; echo stop > $L/exitclass.done; exit 0; fi
coda XC 2; coda B0 2; coda B0 3; coda XC 3
echo "$(date '+%d/%m %T') EXITCLASS CODA DONE"
lab B0 1; lab XC 1; lab XC 2; lab B0 2; lab B0 3; lab XC 3
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') EXITCLASS RUNS DONE"
restore; echo done > $L/exitclass.done
