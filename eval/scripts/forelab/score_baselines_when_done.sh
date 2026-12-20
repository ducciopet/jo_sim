#!/bin/bash
# Score each ROS1 baseline as soon as its 6 ForeLab runs are done (chain_all.log), then SINS in the same aggregation.
cd /home/duccio/Desktop/jo_sim_sins; L=bags/forelab_loq/chain_all.log; O=bags/forelab_loq/eval/baselines_eval.log
python3 eval/scripts/forelab/forelab_baselines_eval.py SINS >> $O 2>&1
for m in dynablox mdetector xu lvdot; do
  until grep -q "end ${m}F3_forelab_steady" $L; do sleep 60; done
  nice -n 19 python3 eval/scripts/forelab/forelab_baselines_eval.py $m >> $O 2>&1; echo "SCORED $m" >> $O
done
