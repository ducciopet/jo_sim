#!/bin/bash
# 22/12: per-class (S2 x3, CODa unseen), velocity (CODa unseen, JRDB) under both rules -> <out>/{per_class,velocity}/<rule>/
cd "$(dirname "$0")/../../.."; O=$1; D=${SINS_DATA:-/media/duccio/KINGSTON/datasets_SINS}/derived; mkdir -p $O/per_class $O/velocity
for r in before joint; do
  for k in 1 2 3; do t=S2; [ $k != 1 ] && t=S2r$k; d=$O/runs_r$k; mkdir -p $d; for x in $D/sins_final_v2/coda_new/*_r$k/${t}_v2_coda*; do case $x in *_logs) ;; *) ln -sfn $x $d/$(basename $x | sed 's/.*_v2_//');; esac; done
    python3 eval/diagnostics/per_class.py --windows coda2_w1 coda2_w2 coda2_w3 coda2_w4 coda3_w1 coda3_w2 coda18_w1 coda18_w2 coda18_w3 --run-tpl "$d/{w}" --bags $D/coda_windows --ignore-order $r --out $O/per_class/${r}_v2_r$k.json > /dev/null & done; wait
  python3 eval/scripts/analysis/velocity_coda_e4.py --splits new --skip M-detector LV-DOT --jobs 8 --ignore-order $r --out $O/velocity/$r > $O/velocity/$r.txt 2>&1
  I=$D/final_inputs/jrdb; V=$O/velocity/$r/jrdb; mkdir -p $V; for s in clark0 clark1 forbes huangb packard2 tressider2; do
    c="--gt-csv $I/${s}_gt.csv --odom $I/${s}_odom --range 15 --extra-ignore $I/${s}_pano.csv --ignore-order $r"
    python3 eval/analysis/velocity_eval.py $c --method csv --run $D/baselines_ext/crossdomain/ST/jrdb/$s.csv --out $V/ST_$s.json > /dev/null &
    for k in 1 2 3; do t=S2; [ $k != 1 ] && t=S2r$k; python3 eval/analysis/velocity_eval.py $c --run $D/sins_final_v2/jrdb/${s}_r$k/${t}_v2_jrdb_$s --out $V/SINS_${t}_$s.json > /dev/null & done; wait; done
  for m in ST SINS; do python3 eval/analysis/velocity_eval.py --pool $V/${m}_*.json --out $O/velocity/jrdb_${m}_$r.json > /dev/null; done
done
echo EXTRA DONE
