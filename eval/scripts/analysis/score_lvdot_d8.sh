#!/bin/bash
# D8 (11/12): score the LV-DOT CODa rerun with faithful input (odom z -> 0, colour topic fixed; lab, NAS baselines_ext/lvdot/coda_v3)
# with exactly the flags of the coda_v2 LV-DOT scoring (eval_final/coda_new/<view>/LVDOTF*_coda*.json config), views e3, pdprev, all360, state, state_raw.
# Output eval/results/final_v2/review/lvdot_v3/<view>/LVDOTV3F{,2,3}_<window>.json. Skips existing files.
cd $(dirname $0)/../../..
D=/mnt/nas-imperatore/datasets_SINS/derived; R=$D/baselines_ext/lvdot/coda_v3; W=$D/coda_windows; O=eval/results/final_v2/review/lvdot_v3
COMMON="--method lvdot --range 20 --ignore-dist 1.0 --min-range 1.2 --max-height 2.5 --min-pts 1 --ignore-undefined --dyn-speed 0.3 --match-dist 1.0 --points-min-cluster 20 --extra-ignore-dist 0.3 --extra-ignore-dt 0.5 --frames all --coda-root $D/../CODa"
for b in $R/lvdotF?_coda*.bag; do
  n=$(basename $b .bag); k=${n:6:1}; w=${n#lvdotF?_}; tag=LVDOTV3F; [ $k = 1 ] || tag=LVDOTV3F$k
  for v in e3 pdprev all360 state state_raw; do
    case $v in e3) X="--baseline-state none";; pdprev) X="--baseline-state none --pd-prev-observable";; all360) X="--baseline-state none --pd-everywhere";;
      state) X="--state-buffer 0.5 --baseline-state debounced";; state_raw) X="--state-buffer 0.5 --baseline-state raw";; esac
    o=$O/$v/${tag}_$w.json; [ -s $o ] && continue; mkdir -p $O/$v
    python3 eval/coda_eval.py --run $b --gt $W/${w}_gt.csv --odom $W/${w}_odom $COMMON $X --out $o > /dev/null 2>&1 || echo "FAIL $v $n"
  done
  echo "$(date +%T) $n"
done
