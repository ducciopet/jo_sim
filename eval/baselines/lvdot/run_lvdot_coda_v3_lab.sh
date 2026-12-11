#!/bin/bash
# LAB PC copy of run_lvdot_coda_v3.sh (11/12, user OK typed in the lab session; paths only: B, venv, NAS, CODa root, safe_rm_lab, one-run script _lab). D8 driver (LV-DOT CODa rerun, faithful input; user OK typed in the Dell session 11/12): adaptation of run_lvdot_coda_v2.sh. One run = run_lvdot_coda_d8.sh (zeroed odom z + colour topic, nothing else).
# Windows: 9 unseen stereo-only (2_w1-4, 3_w1-2, 18_w1-3) + 6 exposed ZED (11_w1-3, 12_w1-3), reps 1-3; override with WINDOWS="coda2_w3" REPS="1" for a pilot. Local names d8F<rep>_<window> (the older lvdotF* files stay untouched),
# archived to the NAS as lvdot/coda_v3/lvdotF<rep>_<window>.bag after an md5 check against the LOCAL file (3 tries); the staged local files are removed with safe_rm (never anything on the NAS).
# A run without .done / bag, with 'process has died' in detector.log, or whose detector.log shows no colour image received, is rerun ONCE identically (both tries in crashes.log).
export PATH=$HOME/.venvs/lvdot_d8/bin:$PATH
D=$(cd $(dirname $0) && pwd); B=/home/punk-opc/Desktop/jo_sim_sins/bags/final_scratch/lvdot_d8; OUT=/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext/lvdot/coda_v3; mkdir -p $OUT $B/lvdot_out
. $D/../safe_rm_lab.sh
WINDOWS=${WINDOWS:-"coda2_w1 coda2_w2 coda2_w3 coda2_w4 coda3_w1 coda3_w2 coda18_w1 coda18_w2 coda18_w3 coda11_w1 coda11_w2 coda11_w3 coda12_w1 coda12_w2 coda12_w3"}; REPS=${REPS:-"1 2 3"}
for w in $WINDOWS; do
  [ -d $B/coda/${w}_odom ] || { echo "$(date +%T) missing input $B/coda/${w}_odom"; continue; }
  for rep in $REPS; do
    n=d8F${rep}_$w; f=lvdotF${rep}_$w; [ -e $OUT/$f.bag ] && { echo "skip $f"; continue; }
    for try in 1 2; do
      safe_rm $B/lvdot_out/$n.bag $B/lvdot_out/$n.done; docker rm -f lvdot_run > /dev/null 2>&1
      CODA=/mnt/nas-imperatore/datasets_SINS/CODa timeout -k 30 2400 bash $D/run_lvdot_coda_d8_lab.sh $w $n > $B/lvdot_out/$n.run.log 2>&1; rc=$?
      sz=$(stat -c %s $B/lvdot_out/$n.bag 2>/dev/null || echo 0); died=$(grep -c "process has died" $B/lvdot_out/${n}_logs/detector.log 2>/dev/null); died=${died:-0}
      if [ -e $B/lvdot_out/$n.done ] && [ $sz -gt 100000 ] && [ "$died" = 0 ]; then ok=1; break; fi
      ok=0; echo "$(date +%F\ %T) CRASH/FAIL $n try $try rc=$rc size=$sz died=$died" | tee -a $OUT/crashes.log
    done
    if [ $ok = 1 ]; then
      a=$(md5sum < $B/lvdot_out/$n.bag | cut -d' ' -f1); okc=0
      for t in 1 2 3; do cp $B/lvdot_out/$n.bag $OUT/$f.bag.tmp 2>/dev/null && sync && [ "$(md5sum < $OUT/$f.bag.tmp | cut -d' ' -f1)" = "$a" ] && { mv -f $OUT/$f.bag.tmp $OUT/$f.bag; okc=1; break; }; safe_rm_tmp $OUT/$f.bag.tmp; sleep 20; done
      if [ $okc = 1 ]; then echo "$a  $f.bag  $sz bytes  runs: $try" >> $OUT/MD5SUMS.txt; mkdir -p $OUT/logs/$f; cp $B/lvdot_out/${n}_logs/* $OUT/logs/$f/ 2>/dev/null; cp $B/lvdot_out/$n.run.log $OUT/logs/$f/run.log; echo "$(date +%T) done $f (tries $try)"; else echo "$(date +%T) ARCHIVE FAILED $f"; fi
    else echo "$(date +%T) FAILED TWICE $f"; fi
  done
  # staged input of the window is kept until all its reps are done, then removed (local only)
  safe_rm $B/lvdot_tmp/in_$w.bag
done
echo LVDOTV3DONE
