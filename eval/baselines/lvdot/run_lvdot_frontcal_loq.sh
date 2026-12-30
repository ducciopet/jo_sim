#!/bin/bash
# LV-DOT on CODa 11/12 with the corrected front camera (user OK 30/12/2026): as run_lvdot_coda_v3_lab.sh, 6 windows x 3 reps, one rerun on a crash.
# Input bags from the corrected windows (images identical), parameter file from <frontcal_root>/CODa/calibrations. New output folder.
D=$(cd "$(dirname "$0")" && pwd); R=$(cd "$D/../../.." && pwd); B=$R/bags/final_scratch/lvdot_fc; K=/media/duccio/KINGSTON/datasets_SINS
N=$K/derived/frontcal_root; OUT=$K/derived/baselines_frontcal_30dec/lvdot
# OLDCAL=1: control on this PC with the calibration file of CODa. Needed because LV-DOT (fixed 0.033 s step, 30 Hz timers) ran at 10-23 Hz on the
# lab PC (coda_v3) and runs at 30 Hz here: without it the effect of the calibration and of the rate cannot be told apart.
[ -n "$OLDCAL" ] && { N=$K; OUT=${OUT}_control_oldcal; }
# UNSEEN=1 (user OK 30/12/2026, second one): the 9 windows of sequences 2, 3, 18 at 30 Hz (stereo pair, no front camera: calibration of CODa, unchanged); replaces coda_v3 (lab PC).
[ -n "$UNSEEN" ] && { N=$K; OUT=$K/derived/baselines_ext/lvdot/coda_v4_loq; WINDOWS=${WINDOWS:-coda2_w1 coda2_w2 coda2_w3 coda2_w4 coda3_w1 coda3_w2 coda18_w1 coda18_w2 coda18_w3}; }
mkdir -p "$OUT/logs" "$B"/{coda,lvdot_out,lvdot_tmp}
for w in ${WINDOWS:-coda11_w1 coda11_w2 coda11_w3 coda12_w1 coda12_w2 coda12_w3}; do
  ln -sfn "$N/derived/coda_windows/$w" "$B/coda/$w"; ln -sfn "$N/derived/coda_windows/${w}_odom" "$B/coda/${w}_odom"; ln -sfn "$N/derived/coda_windows/${w}_gt.json" "$B/coda/${w}_gt.json"; [ -n "$UNSEEN" ] && ln -sfn "$N/derived/coda_windows/${w}_stereo" "$B/coda/${w}_stereo"
  for r in ${REPS:-1 2 3}; do f=lvdotF${r}_$w; [ -e "$OUT/$f.bag" ] && continue
    for try in 1 2; do rm -f "$B/lvdot_out/$f".{bag,done}
      CODA=$N/CODa timeout -k 30 2400 bash "$D/run_lvdot_coda_d8_loq.sh" "$w" "$f" > "$B/lvdot_out/$f.run.log" 2>&1; rc=$?
      sz=$(stat -c %s "$B/lvdot_out/$f.bag" 2>/dev/null || echo 0); died=$(grep -c "process has died" "$B/lvdot_out/${f}_logs/detector.log" 2>/dev/null); ok=0
      [ -e "$B/lvdot_out/$f.done" ] && [ "$sz" -gt 100000 ] && [ "${died:-0}" = 0 ] && { ok=1; break; }; echo "$(date '+%F %T') FAIL $f try $try rc=$rc size=$sz died=$died" | tee -a "$OUT/crashes.log"; done
    [ $ok = 1 ] && cp "$B/lvdot_out/$f.bag" "$OUT/" && cmp "$B/lvdot_out/$f.bag" "$OUT/$f.bag" && { mkdir -p "$OUT/logs/$f"; cp "$B/lvdot_out/${f}_logs/"* "$B/lvdot_out/$f.run.log" "$B/lvdot_tmp/param_$w.yaml" "$OUT/logs/$f/"; echo "$(date +%T) done $f $sz"; }; done
  rm -f "$B/lvdot_tmp/in_$w.bag"; done; echo LVDOT END
