#!/bin/bash
# ForeLab EagerMOT (lab protocol, run_eagermot_campaign.sh): per rep a b c, export_inputs_forelab.py (UniMT CMDT detections
# of unimt<rep> + YOLO boxes of SINS S2/S2r2/S2r3) -> UNCHANGED run_eagermot_jo.py in baselines-em:sins_em. Offline.
set -u
R=/home/duccio/Desktop/jo_sim_sins; cd $R; FL=$R/bags/forelab_loq; E=$FL/eagermot_out; mkdir -p $E
log() { echo "$(date '+%F %T') $*"; }
until grep -q "TRACKERS ALL DONE" $FL/chain_trackers.log; do sleep 30; done
for s in moving steady; do for r in a b c; do
  python3 eval/baselines/eagermot/export_inputs_forelab.py $s $r > $E/export_${r}_$s.log 2>&1 || { log "EXPORT FAILED $r $s: $(tail -1 $E/export_${r}_$s.log)"; continue; }
  docker run --rm -v $E:$E baselines-em:sins_em python eagermot/run_eagermot_jo.py $E/in_${r}_$s.json $E/eagermot${r}_$s.csv > $E/eagermot${r}_$s.log 2>&1
  log "eagermot $r $s rc=$? $(tail -1 $E/export_${r}_$s.log | cut -c1-150) | $(tail -1 $E/eagermot${r}_$s.log | cut -c1-150)"
done; done
log "EAGERMOT ALL DONE"
