#!/bin/bash
# Rerun of the paper-v2 CODa runs whose stereo camera never reached the detector (check 3b of run_sanity.py): 3 finals, 37
# ablation runs, 1 latency run. User OK 23/12/2026 ("Si") in the LOQ - SINS session. Selection criterion = the fault alone, never
# the score. Same sins commit (220a266, binaries md5-checked), profiles (md5 as the original manifests), runner, replay protocol
# and load gate as the originals; machine = LOQ (originals: punk, same GPU; ultralytics/torch versions differ, see manifests).
# A run that fails the sanity check is repeated (max 6 attempts, failed ones kept in _failed). Runs start only on mains power, and
# a run during which the mains was lost is repeated. No scoring here. New folder only, the originals are never touched.
cd "$(dirname "$0")/../../.." || exit 1
export NASROOT=/media/duccio/KINGSTON/datasets_SINS NOSCORE=1 DRY=0
O=$NASROOT/derived/sins_rerun_deadstereo_23dec; CV=coda_vjsye2i2pcar1lccbma_v2; say() { echo "$(date '+%d/%m %T') $*"; }
[ "$(git -C sins rev-parse --short=7 HEAD)" = 220a266 ] || { say "sins not at 220a266"; exit 1; }
docker exec -i jo_sim_sins bash -c 'cd /home/ros/local_install/sins/lib/sins && md5sum -c --quiet' <<M || { say "binary md5 mismatch"; exit 1; }
94edc608d0b84e4141589c3d4d5ce852  dbscan_detector_node
c582d7faf30f036d50afea0d241d3611  preprocessing_node
4d4479a8ad391b3237bfd87c748c16c1  tracker_node
M
ac() { [ "$(cat /sys/class/power_supply/ACAD/online)" = 1 ]; }
waitac() { ac && return; say "waiting for mains power"; until ac; do sleep 20; done; say "mains power on"; }
job() { local out=$1 tag=$2 prof=$3 ds=$4 w=$5 k=$6 n t run S=bags/final_scratch/$4 d=$O/$1/${5}_r$6
  t=$tag; [ "$k" = 1 ] || t=${tag}r$k; run=${t}_v2_coda$w
  for n in 1 2 3 4 5 6; do
    waitac; rm -f "bags/coda/runs/$run.done";
    ( while sleep 5; do ac || { date +%s > "bags/final_scratch/ac_lost"; }; done ) & local W=$!
    rm -f bags/final_scratch/ac_lost
    TAG=$tag PROF=$prof NO=$O/$out REPS=$k bash eval/scripts/final/run_final.sh "$ds" "$w" < /dev/null; local rc=$?
    kill $W 2>/dev/null
    if [ $rc = 0 ] && [ -e "$d/manifest.json" ] && [ ! -e bags/final_scratch/ac_lost ]; then say "OK $out $w r$k attempt $n"; return; fi
    say "FAILED $out $w r$k attempt $n rc $rc ac_lost $([ -e bags/final_scratch/ac_lost ] && echo yes || echo no)"
    local F=$O/_failed/$out/${run}_a$n; mkdir -p "$F"
    for x in "$S/$run" "$S/${run}_logs" "bags/coda/runs/$run" "bags/coda/runs/${run}_logs" "$d" "${d}_rerun"; do
      [ -e "$x" ] && cp -r "$x" "$F/" && rm -rf "${x:?}"; done
    rm -f "$S/requeue.txt"
  done; say "GAVE UP $out $w r$k"; echo "$out $w r$k" >> "$O/gave_up.txt"; }
mkdir -p "$O"; say START
job latency LT2 $CV coda_new 3_w2 1
job final/coda S2 $CV coda 11_w3 1; job final/coda S2 $CV coda 12_w1 1; job final/coda_new S2 $CV coda_new 2_w2 2
abl() { local a=$1 p=$2 i w ds; shift 2; for i in "$@"; do w=${i%:*}; case $w in 1[06]_*) ds=coda ;; *) ds=coda_new ;; esac; job abl/$a/$ds A2$a "$p" $ds "$w" "${i#*:}"; done; }
abl S coda_abl2_semdecay 10_w3:2 10_w4:1 10_w4:3 2_w1:1 2_w2:1 3_w2:3 18_w1:3 18_w2:2 18_w2:3 18_w3:2
abl D coda_abl2_disocc 16_w1:3 2_w1:3 2_w2:3 18_w2:1 18_w2:2
abl M coda_abl2_mergebus 10_w3:1 16_w1:2 16_w1:3 2_w2:3 18_w3:1
abl L coda_abl2_leafconn 10_w4:1 2_w2:1 2_w2:3 18_w1:2 18_w3:1
abl A coda_abl2_anchor 10_w3:3 2_w2:2 18_w2:2 18_w2:3 18_w3:1
abl P coda_abl2_persist 2_w2:2 2_w2:3
export CODA_RUN="STEREO=1 STEREO_ONLY=1 bash /home/ros/bags/replay/run_coda_stereo_only.sh"
abl T $CV 10_w1:1 10_w3:2 10_w4:1 10_w4:2 10_w4:3
say "ALL DONE"
