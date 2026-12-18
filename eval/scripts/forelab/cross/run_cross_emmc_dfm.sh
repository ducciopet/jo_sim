#!/bin/bash
# EMMC (EagerMOT multi-class) and DFM (DeepFusionMOT), runners UNCHANGED as on CODa, on non-CODa items whose ST run is already archived. One run per item.
# usage: run_cross_emmc_dfm.sh <lab|kitti> <item> ...        (kitti: D2=<dir with <item>.csv 2D boxes> in the environment)
D=$(cd $(dirname $0) && pwd); E=$D/..; S=$HOME/sins_baselines/_scratch; PYX=$S/evalenv/bin/python; PYE=$HOME/miniconda3/envs/sins_em/bin/python
NX=/mnt/konstanz/datasets_SINS/derived/baselines_ext/crossdomain
. $E/safe_rm.sh
ds=$1; shift
L=$S/xd/$ds/em; mkdir -p $L/EMMC $L/DFM $NX/EMMC/$ds/raw $NX/DFM/$ds/raw
arch() {  # arch <local file> <nas dir> [name]: copy, verify md5 against the local source, retry up to 3 times
  local f=$1 d=$2 n=${3:-$(basename $1)} a b; a=$(md5sum < $f | cut -d' ' -f1)
  for t in 1 2 3; do cp $f $d/$n.tmp 2>/dev/null && sync && b=$(md5sum < $d/$n.tmp | cut -d' ' -f1) && [ "$a" = "$b" ] && mv -f $d/$n.tmp $d/$n && echo "$a  $n" >> $d/MD5SUMS.txt && return 0; safe_rm_tmp $d/$n.tmp; sleep 20; done
  echo "$(date +%F\ %T) ARCHIVE FAILED $f" | tee -a $d/crashes.log; return 1
}
for it in "$@"; do
  [ -e $NX/EMMC/$ds/raw/$it.archived ] && [ -e $NX/DFM/$ds/raw/$it.archived ] && { echo "$(date +%T) skip $ds $it"; continue; }
  $PYX $D/export_cross_2d.py $ds $it $L/in_$it.json $D2 > $L/export_$it.log 2>&1 || { echo "$(date +%T) EXPORT FAILED $ds $it: $(tail -1 $L/export_$it.log)"; continue; }
  for m in EMMC DFM; do
    case $m in EMMC) run=$E/eagermot/run_eagermot_coda_mc.py;; DFM) run=$E/deepfusionmot/run_deepfusionmot_coda.py;; esac
    ok=0
    for try in 1 2; do
      $PYE $run $L/in_$it.json $L/$m/$it.runner.csv > $L/$m/$it.log 2>&1 && $PYX $D/snap_stamps.py $L/in_$it.json $L/$m/$it.runner.csv $L/$m/$it.csv >> $L/$m/$it.log 2>&1 && { ok=1; break; }
      echo "$(date +%F\ %T) CRASH/FAIL $m $ds $it try $try: $(tail -1 $L/$m/$it.log | cut -c1-200)" | tee -a $NX/$m/$ds/crashes.log
      cp $L/$m/$it.log $L/$m/$it.try$try.log; arch $L/$m/$it.try$try.log $NX/$m/$ds/raw
    done
    [ $ok = 1 ] || { echo "$(date +%T) FAILED TWICE $m $ds $it"; continue; }
    a=1
    arch $L/$m/$it.csv $NX/$m/$ds || a=0
    arch $L/$m/$it.log $NX/$m/$ds/raw || a=0
    arch $L/in_$it.json $NX/$m/$ds/raw in_$it.json || a=0
    arch $L/export_$it.log $NX/$m/$ds/raw export_$it.log || a=0
    [ $a = 1 ] && touch $NX/$m/$ds/raw/$it.archived
    echo "$(date +%T) done $m $ds $it archived=$a $(grep -E 'ms/frame|frames' $L/$m/$it.log | head -1 | cut -c1-220)"
  done
done
echo "XDEMDONE $ds"
