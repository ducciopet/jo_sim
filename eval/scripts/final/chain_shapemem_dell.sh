#!/bin/bash
# CHAIN SHAPEMEM on the DELL (3/12: laptop leaves the NAS at 15:45; the lab PC is busy with L5).
# ACCURACY ONLY (latency stays on the laptop). Needs the user's OK typed in the DELL session, including lifting
# the Dell rule "baselines only, never SINS" for this A/B.
# Arms on the SAME machine (fusion depends on timing, so the laptop's FOVEXIT B0 is not a valid reference here):
#   B0 = paper-v2 CODa profile coda_vjsye2i2pcar1lccbma_v2, binary built from sins shape-memory c997aeb (switch off = paper-v2)
#   SM = coda_v2sm (track_shape_memory on), same binary
# Order interleaved against drift: B0 1, SM 1, SM 2, B0 2, B0 3, SM 3. 54 runs, ~7 h.
# Prerequisites (one-off, see the laptop's message): container jo_sim_sins from NAS docker_images/jo-sim_sins__latest.tar.gz,
# sins checked out at shape-memory and built, cfg generated (make_cfg.py coda_v2sm), CODa dev windows in bags/coda or via NAS.
# Identity check before the runs: with track_shape_memory off, tracker_node c997aeb must give the same tracks as paper-v2
# (it adds only code behind the switch) — the B0 arm doubles as that check against the laptop/lab paper-v2 scores (tolerance: noise floor).
set -u
cd ~/Desktop/jo_sim_sins
export NASROOT=${NASROOT:-/mnt/konstanz/datasets_SINS}
[ -d $NASROOT/derived ] || { echo "FAILED NAS not at $NASROOT"; exit 1; }
[ "$(git -C sins rev-parse --short HEAD)" = c997aeb ] || { echo "FAILED sins not at c997aeb"; exit 1; }
N=$NASROOT/derived/sins_final/dev/shapemem_dell; F="bash eval/scripts/final/run_final.sh"; export DRY=${DRY:-0}
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"
arm() { case $1 in B0) P=coda_vjsye2i2pcar1lccbma_v2 ;; SM) P=coda_v2sm ;; esac
  echo "$(date '+%d/%m %T') SHAPEMEM_DELL $1 r$2"
  PROF=$P TAG=$1 REPS=$2 NO=$N/coda/$1 RES=eval/results/dev/shapemem_dell/coda/$1 $F coda $W; }
echo "$(date '+%d/%m %T') SHAPEMEM_DELL START host $(hostname) sins $(git -C sins rev-parse --short HEAD) md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12)"
arm B0 1; arm SM 1; arm SM 2; arm B0 2; arm B0 3; arm SM 3
echo "$(date '+%d/%m %T') SHAPEMEM_DELL DONE"
