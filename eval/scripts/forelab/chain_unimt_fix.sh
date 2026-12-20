#!/bin/bash
# 20/12: UniMT ForeLab redo (19/12 runs had no colour images: decoder now runs with python3.10, which has cv2), then
# UniMT tracks -> CSV, EagerMOT (export_inputs_forelab.py on the UniMT detections), full re-score + table (UniMT, EagerMOT added).
set -u
R=/home/duccio/Desktop/jo_sim_sins; cd $R; FL=$R/bags/forelab_loq; L=$FL/chain_calib.log; X=$R/eval/scripts/forelab
log() { echo "$(date '+%F %T') $* | df $(df -h --output=avail / | tail -1 | tr -d ' ')" >> $L; }
log "=== unimt fix start"
for s in moving steady; do for r in a b c; do
  f=$FL/ros1_out/unimt${r}_forelab_$s; log "start unimt$r $s"
  bash $X/run_forelab_unimt.sh $s $r > ${f}_run.log 2>&1
  n=$(python3 -c "
from rosbags.highlevel import AnyReader; from pathlib import Path
with AnyReader([Path('$f.bag')]) as rd: print(sum(c.msgcount for c in rd.connections if c.topic=='/unimt/detections'), sum(c.msgcount for c in rd.connections if c.topic=='/unimt/tracks'))" 2>&1)
  log "end unimt$r $s dets/tracks msgs: $n"
  case "$n" in "0 "*|*Error*|"") log "UNIMT PRODUCED NOTHING: STOP"; exit 1;; esac
  python3 eval/baselines/unimt/tracks_to_csv.py $f.bag $f.csv >> $L 2>&1 || log "CSV FAILED unimt$r $s"
done; rm -f -- "$FL/ros1_in/unimt_${s:?}.bag"; done
E=$FL/eagermot_out; mkdir -p $E
for s in moving steady; do for r in a b c; do
  python3 eval/baselines/eagermot/export_inputs_forelab.py $s $r > $E/export_${r}_$s.log 2>&1 || { log "EAGERMOT EXPORT FAILED $r $s: $(tail -1 $E/export_${r}_$s.log)"; continue; }
  docker run --rm -v $E:$E baselines-em:sins_em python eagermot/run_eagermot_jo.py $E/in_${r}_$s.json $E/eagermot${r}_$s.csv > $E/eagermot${r}_$s.log 2>&1
  log "eagermot $r $s rc=$? $(tail -1 $E/eagermot${r}_$s.log | cut -c1-150)"
done; done
log "scoring (all)"
GTDIR=prepared_calib EVOUT=$FL/eval/calib XUYOLO=1 PDPREV=1 TRACKERS=1 LIDARONLY_DIR=$FL/lidaronly bash $X/forelab_e3_eval.sh >> $L 2>&1
mkdir -p eval/results/forelab/coda_eval_calib && cp -r $FL/eval/calib/{e3,state,pdprev,cmds.txt} eval/results/forelab/coda_eval_calib/
FORELAB_EVAL=eval/results/forelab/coda_eval_calib FORELAB_RES=eval/results/forelab/res_forelab_calib.json FORELAB_EXTRA=1 \
  python3 $X/forelab_e3_table.py >> $L 2>&1; log "table rc=$?"
log "=== UNIMT FIX ALL DONE"
