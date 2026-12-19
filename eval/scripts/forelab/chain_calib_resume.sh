#!/bin/bash
# Resume of chain_calib_night.sh after its 07:36 stop (19/12: local disk full during UniMT a moving, whose recording is lost).
# Same commands as its step 4 from UniMT on, then step 5 again (scoring of all methods incl. the trackers) once.
# Waits until no coda_eval job runs (real-time UniMT must not share the CPU).
set -u
R=/home/duccio/Desktop/jo_sim_sins; cd $R; FL=$R/bags/forelab_loq; L=$FL/chain_calib.log; X=$R/eval/scripts/forelab; C=$FL/cross; XC=$X/cross
log() { echo "$(date '+%F %T') $* | df $(df -h --output=avail / | tail -1 | tr -d ' ')" >> $L; }
need() { local f; f=$(df --output=avail -BG / | tail -1 | tr -dc 0-9); [ "$f" -ge "$1" ] || { log "DISK LOW ($f G < $1 G) before $2: STOP"; exit 1; }; }
while pgrep -f "[c]oda_eval.py" > /dev/null; do sleep 30; done
log "=== resume (UniMT, EMMC/DFM, EagerMOT, scoring)"
for s in moving steady; do for r in a b c; do
  [ -s $FL/ros1_out/unimt${r}_forelab_$s.bag ] && [ $(stat -c %s $FL/ros1_out/unimt${r}_forelab_$s.bag) -gt 100000 ] && { log "skip unimt$r $s"; continue; }
  need 3 "unimt $r $s"; log "start unimt$r $s"
  bash $X/run_forelab_unimt.sh $s $r > $FL/ros1_out/unimt${r}_forelab_${s}_run.log 2>&1; log "end unimt$r $s rc=$? size=$(stat -c %s $FL/ros1_out/unimt${r}_forelab_$s.bag 2>/dev/null)"
done; rm -f -- "$FL/ros1_in/unimt_${s:?}.bag"; done
mkdir -p $C/em/EMMC $C/em/DFM
for s in moving steady; do
  python3 $XC/export_cross_2d.py forelab $s $C/em/in_$s.json > $C/em/export_$s.log 2>&1 || { log "EXPORT2D FAILED $s: $(tail -1 $C/em/export_$s.log)"; continue; }
  for m in EMMC DFM; do
    case $m in EMMC) run=eagermot/run_eagermot_coda_mc.py;; DFM) run=deepfusionmot/run_deepfusionmot_coda.py;; esac
    docker run --rm -v $C:$C baselines-em:sins_em python $run $C/em/in_$s.json $C/em/$m/$s.runner.csv > $C/em/$m/$s.log 2>&1 \
      && python3 $XC/snap_stamps.py $C/em/in_$s.json $C/em/$m/$s.runner.csv $C/em/$m/$s.csv >> $C/em/$m/$s.log 2>&1
    log "$m $s rc=$? $(tail -1 $C/em/$m/$s.log | cut -c1-150)"
  done
done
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
log "=== CALIB ALL DONE (resume)"
