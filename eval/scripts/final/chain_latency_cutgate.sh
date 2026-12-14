#!/bin/bash
# Laptop latency of the gated cut (14/12, user: "parti con la latenza sul portatile"): B0 coda_v2sf vs SLG coda_v4slg on the
# 9 CODa unseen windows, 1 rep, v4-cutgate 608c0bf build. Same gate/disk guard as the finals; outputs kept apart from paper latency.
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived
W="2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3"
run() { local tag=$1 prof=$2
  DRY=0 TAG=$tag REPS=1 PROF=$prof NO=$N/sins_latency_laptop_cutgate/$tag RES=eval/results/latency_laptop_cutgate/$tag \
    bash eval/scripts/final/run_final.sh coda_new $W; }
echo "$(date +%T) start"
run LGB0 coda_v2sf;  echo "$(date +%T) B0 done"
run LGSLG coda_v4slg; echo "$(date +%T) SLG done"
echo "$(date +%T) ALL DONE"
