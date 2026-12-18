#!/bin/bash
# CODa-trained ST (CenterPoint-CODa + SimpleTrack, UNCHANGED eval/baselines/unimt/infer_coda.py, score > 0.1) on non-CODa data: one run per item. Inputs adapted only as declared in make_manifest_cross.py.
# usage: run_cross_st.sh <kitti|jrdb|doals|lab> <item> ...
# Per item: manifest + scans (local) -> infer_coda.py in unimt-noetic:upstream -> to_spec_csv.py -> NAS derived/baselines_ext/crossdomain/ST/<ds>/<item>.csv (+ raw/ tracks, dets, log, input json),
# md5 against the local file, then the local scans are removed (safe_rm). A failed run is repeated ONCE with identical settings; both tries are logged in crashes.log.
D=$(cd $(dirname $0) && pwd); U=$D/../unimt; S=$HOME/sins_baselines/_scratch; PY=$S/evalenv/bin/python; N=/mnt/konstanz/datasets_SINS/derived
. $D/../safe_rm.sh
ds=$1; shift
L=$S/xd/$ds; OUT=$N/baselines_ext/crossdomain/ST/$ds
mkdir -p $L/out $OUT/raw
arch() {  # arch <local file> <nas dir> [name on nas]: copy, verify md5 against the local source, retry up to 3 times
  local f=$1 d=$2 n=${3:-$(basename $1)} a b; a=$(md5sum < $f | cut -d' ' -f1)
  for t in 1 2 3; do cp $f $d/$n.tmp 2>/dev/null && sync && b=$(md5sum < $d/$n.tmp | cut -d' ' -f1) && [ "$a" = "$b" ] && mv -f $d/$n.tmp $d/$n && echo "$a  $n" >> $d/MD5SUMS.txt && return 0; safe_rm_tmp $d/$n.tmp; sleep 20; done
  echo "$(date +%F\ %T) ARCHIVE FAILED $f" | tee -a $OUT/crashes.log; return 1
}
for it in "$@"; do
  [ -e $OUT/raw/$it.archived ] && { echo "$(date +%T) skip $ds $it"; continue; }
  if [ $ds = lab ]; then
    sensor=$N/lab_qualisys/bags_benchmark/duccio_test_${it}_0; odom=$N/lab_qualisys/replay/odom_${it}
  else
    sensor=$N/final_inputs/$ds/$it; odom=$N/final_inputs/$ds/${it}_odom
  fi
  safe_rm $L/$it $L/$it.npz
  t0=$(date +%s)
  $PY $D/make_manifest_cross.py $sensor $odom $L $it > $L/out/$it.export.log 2>&1 || { echo "$(date +%F\ %T) EXPORT FAILED $ds $it: $(tail -1 $L/out/$it.export.log)" | tee -a $OUT/crashes.log; continue; }
  t1=$(date +%s); n=$($PY -c "import numpy as np; print(len(np.load('$L/$it.npz')['t_ns']))")
  ok=0
  for try in 1 2; do
    docker rm -f xd_st > /dev/null 2>&1
    nice -n 10 docker run --rm --gpus all --name xd_st -v $L:$L -v $U:/jo:ro unimt-noetic:upstream \
      bash -c "cd /ws && python3.10 -u /jo/infer_coda.py $L/$it.npz $L/out/${it}_tracks.csv $L/out/${it}_dets.csv" > $L/out/$it.log 2>&1
    rc=$?
    nt=$(tail -n +2 $L/out/${it}_tracks.csv 2>/dev/null | cut -d, -f1 | sort -u | wc -l)
    [ $rc = 0 ] && [ "$(tail -1 $L/out/$it.log)" = done ] && [ "$nt" = "$n" ] && { ok=1; break; }
    echo "$(date +%F\ %T) CRASH/FAIL $ds $it try $try rc=$rc scans_in_output=$nt/$n: $(tail -1 $L/out/$it.log | cut -c1-200)" | tee -a $OUT/crashes.log
    cp $L/out/$it.log $L/out/$it.try$try.log; arch $L/out/$it.try$try.log $OUT/raw
  done
  [ $ok = 1 ] || { echo "$(date +%T) FAILED TWICE $ds $it"; continue; }
  t2=$(date +%s)
  $PY $U/to_spec_csv.py $L/out/${it}_tracks.csv $L/out/$it.csv > $L/out/$it.spec.txt 2>&1 || { echo "$(date +%T) CONVERT FAILED $ds $it"; continue; }
  a=1
  arch $L/out/$it.csv $OUT || a=0
  for f in $L/out/${it}_tracks.csv $L/out/${it}_dets.csv $L/out/$it.log $L/${it}_input.json; do arch $f $OUT/raw || a=0; done
  [ $a = 1 ] && touch $OUT/raw/$it.archived
  safe_rm $L/$it
  echo "$(date +%T) done $ds $it scans=$n export=$((t1-t0))s infer=$((t2-t1))s $(cat $L/out/$it.spec.txt | sed 's/.*csv //') archived=$a"
done
echo "XDSTDONE $ds"
