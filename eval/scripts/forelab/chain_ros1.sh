#!/bin/bash
# ForeLab ROS1 baselines on the LOQ (18/12/2026): after the SINS chain (never two heavy jobs together), method by
# method, reps F F2 F3 (as lab_laptop), both sequences; input bags of a method removed after its 6 runs (disk).
export DYNABLOX_LAT_MS=49.2  # May-lab median scan arrival latency (bag time - stamp), 1942 and 1950 both p50 49.2 ms (p5 44.8, p95 50.4)
cd /home/duccio/Desktop/jo_sim_sins; FL=bags/forelab_loq; L=$FL/chain_ros1.log
until grep -q "ALL DONE" $FL/chain_sins.log 2>/dev/null; do sleep 60; done
for m in dynablox mdetector xu lvdot; do
  for rep in F F2 F3; do for s in moving steady; do
    [ -s $FL/ros1_out/${m}${rep}_forelab_$s.bag ] && { echo "skip $m $rep $s" >> $L; continue; }
    echo "$(date '+%F %T') start $m $rep $s load $(cut -d' ' -f1 /proc/loadavg)" >> $L
    bash eval/scripts/forelab/run_forelab_ros1.sh $m $s $rep >> $FL/ros1_out/chain_$m.out 2>&1
    echo "$(date '+%F %T') end $m $rep $s rc=$? size=$(du -sh $FL/ros1_out/${m}${rep}_forelab_$s.bag 2>/dev/null | cut -f1)" >> $L
  done; done
  rm -f -- "$FL"/ros1_in/"${m:?}"_moving.bag "$FL"/ros1_in/"${m:?}"_steady.bag
done
echo "$(date '+%F %T') ALL DONE" >> $L
