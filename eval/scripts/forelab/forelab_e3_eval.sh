#!/bin/bash
# ForeLab scored with the CODa paper evaluator (coda_eval.py), views as tab:res-coda (e3 = --ignore-undefined) and
# tab:res-states ('state' = e3 + --state-buffer 0.5). ForeLab GT (forelab_prepare.py) is in the CODa CSV format, odom = mocap
# frame (alignment_S2 identity: |t| < 3e-6). ForeLab-specific: --min-pts -1 (no LiDAR visibility in the mocap GT, npts=-1:
# every row is visible), --points-min-cluster 5 (VLP-16, as the lab). Xu: same topic/adapter as LV-DOT. Pure evaluation.
set -u
R=/home/duccio/Desktop/jo_sim_sins; cd "$R"
# env: GTDIR (default prepared_lever; prepared_calib = in_fov with the corrected camera), EVOUT, LIDARONLY_DIR (Dynablox / M-det runs)
FL=bags/forelab_loq; P=$FL/${GTDIR:-prepared_lever}; OUT=${EVOUT:-$FL/eval/e3}; LO=${LIDARONLY_DIR:-$FL/ros1_out}; mkdir -p "$OUT"
jobs=()
for seq in moving steady; do
  for t in S2 S2r2 S2r3; do jobs+=("sins|$FL/runs/${t}_forelab_$seq|${t}|$seq"); done
  for m in dynablox mdetector lvdot xu ${XUYOLO:+xuyolo}; do for rep in F F2 F3; do
    meth=$m; case $m in xu|xuyolo) meth=lvdot;; esac; d=$FL/ros1_out; case $m in dynablox|mdetector) d=$LO;; esac
    jobs+=("$meth|$d/${m}${rep}_forelab_$seq.bag|${m}${rep}|$seq"); done; done
  if [ -n "${TRACKERS:-}" ]; then   # CSV trackers (TRACKERS=1): ST, EMMC, DFM, EagerMOT a/b/c, methods as the CODa baselines
    C=$FL/cross; for tr in "simpletrack|$C/out/${seq}_tracks.csv|ST" "eagermot|$C/em/EMMC/$seq.csv|EMMC" "deepfusionmot|$C/em/DFM/$seq.csv|DFM" \
      "eagermot|$FL/eagermot_out/eagermota_$seq.csv|eagermota" "eagermot|$FL/eagermot_out/eagermotb_$seq.csv|eagermotb" "eagermot|$FL/eagermot_out/eagermotc_$seq.csv|eagermotc" \
      "simpletrack|$FL/ros1_out/unimta_forelab_$seq.csv|unimta" "simpletrack|$FL/ros1_out/unimtb_forelab_$seq.csv|unimtb" "simpletrack|$FL/ros1_out/unimtc_forelab_$seq.csv|unimtc"; do
      IFS='|' read meth run tag <<<"$tr"; [ -s "$run" ] && jobs+=("$meth|$run|$tag|$seq"); done
  fi
done
for j in "${jobs[@]}"; do
  IFS='|' read meth run tag seq <<<"$j"
  for v in "e3|--ignore-undefined" "state|--ignore-undefined --state-buffer 0.5" ${PDPREV:+"pdprev|--ignore-undefined --pd-prev-observable"}; do
    vn=${v%%|*}; fl=${v#*|}
    # CSV trackers: state and pdprev views with --baseline-state debounced, as the CODa baselines (eval_final/coda_new/{state,pdprev} configs)
    case $meth in simpletrack|eagermot|deepfusionmot) [ $vn != e3 ] && fl="$fl --baseline-state debounced";; esac
    echo "python3 eval/coda_eval.py --method $meth --run $run --gt $P/forelab_${seq}_gt.csv --odom $P/odom_forelab_$seq $fl --min-pts -1 --points-min-cluster 5 --out $OUT/$vn/${tag}_$seq.json > $OUT/$vn/${tag}_$seq.log 2>&1 || echo FAIL $vn $tag $seq"
  done
done > "$OUT/cmds.txt"
mkdir -p "$OUT/e3" "$OUT/state" "$OUT/pdprev"
xargs -P 4 -I{} bash -c '{}' < "$OUT/cmds.txt"
echo "E3 DONE $(ls $OUT/e3/*.json | wc -l) $(ls $OUT/state/*.json | wc -l)"
