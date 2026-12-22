#!/bin/bash
# Score CODa runs with the same views/flags as run_final.sh score(), inside a throwaway container of jo-sim_sins:latest, for
# machines whose host python lacks the eval packages (Alienware, 22/12). Packages (docker/requirements_eval.txt + scipy 1.18.1 +
# scikit-learn 1.10.0) live in ~/.cache/sins_eval_pylib (pip --target). No NAS: NASROOT = local copy.
# Usage: rescore_local.sh <runs dir with <arm>/<item>_r<k>> <results dir> [arms...]     JOBS=10   EXTRA="--ignore-order joint" = e4 (no persistence)
R=/home/duccio/Desktop/jo_sim_sins; D=/home/duccio/datasets_SINS; N=$1; RES=$2; shift 2
[ -d "$N" ] || { echo "no runs dir $N"; exit 1; }
if [ -z "$IN" ]; then cd $R; mkdir -p "$RES"
  exec docker run --rm --network none -u $(id -u):$(id -g) -e IN=1 -e EXTRA="$EXTRA" -e JOBS=${JOBS:-10} -e OMP_NUM_THREADS=1 -e OPENBLAS_NUM_THREADS=1 -e NASROOT=$D \
    -e PYTHONPATH=/pylib -v $HOME/.cache/sins_eval_pylib:/pylib:ro -v $R:$R -v $D:$D:ro -w $R --entrypoint bash jo-sim_sins:latest $R/eval/scripts/final/rescore_local.sh "$N" "$RES" "$@"; fi
export EXTRA C=$D/derived/coda_windows RES
one() { d=$1; a=$(basename $(dirname $d)); b=$(basename $d); it=${b%%_r[0-9]*}; rs=${b#${it}_r}; k=${rs%%_*}; sfx=""; [[ $rs == *_rerun ]] && sfx=_rerun
  t=$a; [ $k = 1 ] || t=${a}r$k; c=$it; [[ $c == *_* ]] || c=0_$c; run=$d/${t}_v2_coda$c; [ -d $run ] || { echo "MISSING $run"; return; }
  B="--run $run --gt $C/coda${c}_gt.csv --odom $C/coda${c}_odom"
  for v in "e3|--ignore-undefined" "e3ib|--ignore-undefined --ignore-box" "state|--ignore-undefined --state-buffer 0.5" "pdprev|--ignore-undefined --pd-prev-observable" \
           "dyn0.2|--ignore-undefined --state-buffer 0.5 --dyn-speed 0.2" "dyn0.4|--ignore-undefined --state-buffer 0.5 --dyn-speed 0.4"; do
    for F in all testing; do o=$RES/$a/${v%%|*}; [ $F = testing ] && o=$o/test; mkdir -p $o
      python3 eval/coda_eval.py ${v#*|} $EXTRA --frames $F $B --out $o/${t}_$it$sfx.json > /dev/null 2>&1 || echo "SCORE FAILED ${v%%|*} $F $run"; done; done
  [ -n "$EXTRA" ] || { mkdir -p $RES/$a/persistence; python3 eval/scripts/analysis/persistence.py $B --out $RES/$a/persistence/${t}_$it$sfx.json > /dev/null 2>&1 || echo "SCORE FAILED persistence $run"; }
  echo "scored $a $b"; }
export -f one
for a in "${@:-$(ls $N)}"; do for x in $a; do ls -d $N/$x/*_r*; done; done | xargs -P ${JOBS:-10} -I{} bash -c 'one {}'
echo RESCORE DONE
