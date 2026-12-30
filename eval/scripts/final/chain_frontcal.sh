#!/bin/bash
# CODa windows with a front camera, rerun with the corrected calibration of that camera (user OK 30/12/2026, "Si", LOQ - SINS session).
# SINS paper-v2 frozen: same commit (220a266, binaries md5-checked), profiles, runner, protocol and gate as the finals; only the input bag
# changes (coda_front_calib.py). 58 finals (0/10 x 5 reps, 11/12 x 3), 168 ablation runs on 0/10 (A D L M P S Z x 3), 9 controls with the OLD
# bag (0_w1, 10_w4, 12_w1 x 3). Arms interleaved per repetition and window. Stereo of sequence 10: _stereo, as in the finals (28/11).
# READING RULE OF THE CONTROL, fixed before any score: errors (all360, e4) of the old-bag runs of this PC against the range of the archived
# finals, window by window: inside = no sign that PC/day matters; outside = declared in the paper. The paper reports the corrected-calibration
# numbers in either case. No scoring here. Failed runs (sanity, mains lost, wrong calibration recorded) are repeated, max 6, kept in _failed.
cd "$(dirname "$0")/../../.." || exit 1
K=/media/duccio/KINGSTON/datasets_SINS; NEW=$K/derived/frontcal_root; O=$K/derived/sins_frontcal_30dec; CV=coda_vjsye2i2pcar1lccbma_v2
export NOSCORE=1 DRY=0 PATH=$HOME/.venvs/sins_eval/bin:$PATH; unset STEREO_TC STEREO_SUFFIX; say() { echo "$(date '+%d/%m %T') $*"; }
[ "$(git -C sins rev-parse --short=7 HEAD)" = 220a266 ] || { say "sins not at 220a266"; exit 1; }
docker exec -i jo_sim_sins bash -c 'cd /home/ros/local_install/sins/lib/sins && md5sum -c --quiet' <<M || { say "binary md5 mismatch"; exit 1; }
94edc608d0b84e4141589c3d4d5ce852  dbscan_detector_node
c582d7faf30f036d50afea0d241d3611  preprocessing_node
4d4479a8ad391b3237bfd87c748c16c1  tracker_node
M
# a real local folder would shadow the staged bag (run_final.sh keeps real files)
for w in 0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 11_w1 11_w2 11_w3 12_w1 12_w2 12_w3; do
  [ -e bags/coda/coda$w ] && [ ! -L bags/coda/coda$w ] && { say "local bags/coda/coda$w would shadow the input: stop"; exit 1; }; done
ac() { [ "$(cat /sys/class/power_supply/ACAD/online)" = 1 ]; }
waitac() { ac && return; say "waiting for mains power"; until ac; do sleep 20; done; say "mains power on"; }
job() { local root=$1 want=$2 out=$3 tag=$4 prof=$5 w=$6 k=$7 S=bags/final_scratch/coda d=$O/$3/${6}_r$7 t run c n rc cal F x
  t=$tag; [ "$k" = 1 ] || t=${tag}r$k; c=$w; [[ $c == *_* ]] || c=0_$c; run=${t}_v2_coda$c
  [ -e "$d/OK" ] && return
  for n in 1 2 3 4 5 6; do
    waitac; [ -e "$K/derived" ] || { say "Kingston not mounted: stop"; exit 1; }
    rm -f "bags/coda/runs/$run.done" bags/final_scratch/ac_lost
    ( while sleep 5; do ac || date +%s > bags/final_scratch/ac_lost; done ) & local W=$!
    NASROOT=$root TAG=$tag PROF=$prof NO=$O/$out REPS=$k bash eval/scripts/final/run_final.sh coda "$w" < /dev/null; rc=$?
    kill $W 2>/dev/null
    cal=none; [ -d "$d/$run" ] && cal=$(python3 eval/scripts/final/frontcal_which.py "$d/$run")
    if [ $rc = 0 ] && [ -e "$d/manifest.json" ] && [ ! -e bags/final_scratch/ac_lost ] && [ "$cal" = "$want" ]; then touch "$d/OK"; say "OK $out $w r$k attempt $n calib $cal"; return; fi
    say "FAILED $out $w r$k attempt $n rc $rc calib $cal (want $want) ac_lost $([ -e bags/final_scratch/ac_lost ] && echo yes || echo no)"
    F=$O/_failed/$out/${run}_a$n; mkdir -p "$F"
    for x in "$S/$run" "$S/${run}_logs" "bags/coda/runs/$run" "bags/coda/runs/${run}_logs" "$d" "${d}_rerun"; do [ -e "$x" ] && cp -r "$x" "$F/" && rm -rf "${x:?}"; done
    rm -f "$S/requeue.txt"
  done; say "GAVE UP $out $w r$k"; echo "$out $w r$k" >> "$O/gave_up.txt"; }
new() { job "$NEW" new "$@"; }; old() { job "$K" old "$@"; }
abl() { local a=$1; case $a in
  Z) CODA_RUN="bash /home/ros/bags/replay/run_coda.sh" new abl/Z A2Z $CV "$2" "$3" ;;
  *) local p; case $a in A) p=anchor;; D) p=disocc;; L) p=leafconn;; M) p=mergebus;; P) p=persist;; S) p=semdecay;; esac; new abl/$a A2$a coda_abl2_$p "$2" "$3" ;; esac; }
mkdir -p "$O"; say START
[ -n "$PILOT" ] && { new final S2 $CV w1 1; old control C0 $CV w1 1; say "PILOT END"; exit; }
for k in 1 2 3; do
  for w in w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 11_w1 11_w2 11_w3 12_w1 12_w2 12_w3; do
    new final S2 $CV $w $k
    case $w in w1|10_w4|12_w1) old control C0 $CV $w $k ;; esac
  done; say "finals rep $k done"; done
for k in 4 5; do for w in w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5; do new final S2 $CV $w $k; done; done; say "FINALS DONE"
for k in 1 2 3; do for w in w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5; do for a in A D L M P S Z; do abl $a $w $k; done; done; say "ablation rep $k done"; done
say "ALL DONE; ok $(find "$O" -name OK | wc -l) of 235"
