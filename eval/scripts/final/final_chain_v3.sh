#!/bin/bash
# FINAL RUNS paper-v3 (PREPARED 2/12, NOT RUN; needs the user OK in the lab session): same order, harness, gate, reps and requeue as final_chain.sh (paper-v1).
# Only the profiles (<base>_v3 from make_v3.sh; KITTI = kitti_tracking_v3 with the real-time budget), the tag (S3) and the output folders (sins_final_v3, results/final_v3) change.
cd /home/punk-opc/Desktop/jo_sim_sins
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final_v3
[ "$(git -C sins describe --tags --exact-match 2>/dev/null)" = paper-v3 ] || { echo "sins is not at paper-v3: stop"; exit 1; }
F="bash eval/scripts/final/run_final.sh"; export DRY=0 TAG=S3
L=bags/final_scratch/logs; echo "$(date '+%d/%m %T') FINAL V3 START"
R() { local ds=$1 p=$2; shift 2; PROF=$p NO=$N/$ds RES=eval/results/final_v3/$ds $F $ds "$@"; }
REPS="1 2 3" R coda_new coda_vjsye2i2pcar1lccbma_v3 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3
echo "$(date '+%d/%m %T') CODA_NEW V3 DONE" > $L/v3_coda_new.done
REPS="1 2 3" R kitti kitti_tracking_v3 $(seq -f '%04g' 0 20)
echo "$(date '+%d/%m %T') KITTI V3 DONE" > $L/v3_kitti.done
REPS="1 2 3" R doals doals_v3 hauptgebaeude_1 hauptgebaeude_2 niederdorf_1 niederdorf_2 station_1 station_2 shopville_1 shopville_2
REPS="1 2 3 4 5" R coda coda_vjsye2i2pcar1lccbma_v3 w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1
REPS="1 2 3" R coda coda_vjsye2i2pcar1lccbma_v3 11_w1 11_w2 11_w3 12_w1 12_w2 12_w3
REPS="1 2 3" R jrdb jrdb_v3 forbes huangb packard2 tressider2 clark0 clark1
REPS="1 2 3 4 5 6" R lab lab_ucar1lccbma_v3 20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952
echo "$(date '+%d/%m %T') FINAL V3 ALL DONE" | tee $L/v3.done
