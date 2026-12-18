#!/bin/bash
# ForeLab scored with the CODa paper evaluator (coda_eval.py), views as tab:res-coda (e3 = --ignore-undefined) and
# tab:res-states ('state' = e3 + --state-buffer 0.5). ForeLab GT (forelab_prepare.py) is in the CODa CSV format, odom = mocap
# frame (alignment_S2 identity: |t| < 3e-6). ForeLab-specific: --min-pts -1 (no LiDAR visibility in the mocap GT, npts=-1:
# every row is visible), --points-min-cluster 5 (VLP-16, as the lab). Xu: same topic/adapter as LV-DOT. Pure evaluation.
set -u
R=/home/duccio/Desktop/jo_sim_sins; cd "$R"
FL=bags/forelab_loq; P=$FL/prepared_lever; OUT=$FL/eval/e3; mkdir -p "$OUT"
jobs=()
for seq in moving steady; do
  for t in S2 S2r2 S2r3; do jobs+=("sins|$FL/runs/${t}_forelab_$seq|${t}|$seq"); done
  for m in dynablox mdetector lvdot xu; do for rep in F F2 F3; do
    meth=$m; [ $m = xu ] && meth=lvdot
    jobs+=("$meth|$FL/ros1_out/${m}${rep}_forelab_$seq.bag|${m}${rep}|$seq"); done; done
done
for j in "${jobs[@]}"; do
  IFS='|' read meth run tag seq <<<"$j"
  for v in "e3|--ignore-undefined" "state|--ignore-undefined --state-buffer 0.5"; do
    vn=${v%%|*}; fl=${v#*|}
    echo "python3 eval/coda_eval.py --method $meth --run $run --gt $P/forelab_${seq}_gt.csv --odom $P/odom_forelab_$seq $fl --min-pts -1 --points-min-cluster 5 --out $OUT/$vn/${tag}_$seq.json > $OUT/$vn/${tag}_$seq.log 2>&1 || echo FAIL $vn $tag $seq"
  done
done > "$OUT/cmds.txt"
mkdir -p "$OUT/e3" "$OUT/state"
xargs -P 4 -I{} bash -c '{}' < "$OUT/cmds.txt"
echo "E3 DONE $(ls $OUT/e3/*.json | wc -l) $(ls $OUT/state/*.json | wc -l)"
