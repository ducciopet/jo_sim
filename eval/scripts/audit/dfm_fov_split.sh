#!/bin/bash
# 06 l.25 DFM recall inside / outside the camera FOV on CODa 2/3/18 (audit 17/12/2026). e3 settings of eval_final
# (range 20, ignore-undefined, baseline-state none, level merged); the GT of each window is split by its in_fov column;
# each subset is scored alone with the other subset as ignore regions (--ignore-gt), so a prediction on an agent of the
# other subset is neither TP nor FP. coda2_w1 has no in-FOV row: its 'out' pass runs without --ignore-gt.
# The unsplit pass reproduces eval_final DFM e3 exactly (num_gt 15749, fn 11625, fp 503, idsw 40).
# Result 17/12: recall inside 84.2% (GT 4408), outside 0.4% (GT 10617), outside share 70.7% of the split GT.
O=${O:?out dir}; N=/mnt/nas-imperatore/datasets_SINS/derived
for w in coda2_w1 coda2_w2 coda2_w3 coda2_w4 coda3_w1 coda3_w2 coda18_w1 coda18_w2 coda18_w3; do
  G=$N/coda_windows/${w}_gt.csv
  (head -1 $G; tail -n +2 $G | awk -F, '$16=="True"') > $O/gtin_$w.csv
  (head -1 $G; tail -n +2 $G | awk -F, '$16!="True"') > $O/gtout_$w.csv
  for v in in out; do o=$([ $v = in ] && echo out || echo in)
    IG="--ignore-gt $O/gt${o}_$w.csv"; [ $(wc -l < $O/gt${o}_$w.csv) -le 1 ] && IG=""
    [ $(wc -l < $O/gt${v}_$w.csv) -le 1 ] && continue
    timeout 900 python3 eval/coda_eval.py --run $N/baselines_ext/deepfusionmot/coda_2_3_18/$w.csv --gt $O/gt${v}_$w.csv $IG \
      --odom $N/coda_windows/${w}_odom --method deepfusionmot --range 20 --ignore-undefined --baseline-state none \
      --coda-root /mnt/nas-imperatore/datasets_SINS/CODa --out $O/${v}_$w.json > $O/${v}_$w.log 2>&1 || echo "FAIL $v $w"
  done
done
