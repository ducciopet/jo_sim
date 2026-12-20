#!/bin/bash
# ForeLab SINS scoring (lever-arm odometry), after the 6 SINS runs: run_own_eval.py as FORELAB_RUNS_BRIEF.md
cd /home/duccio/Desktop/jo_sim_sins/eval; F=../bags/forelab_loq/eval
until grep -q "end SINS steady S2r3" ../bags/forelab_loq/chain_all.log; do sleep 60; done
nice -n 19 python3 run_own_eval.py --runs $F/runs --mocap $F/mocap --mocap-format posestamped --person-prefix Casco_ --robot-body Jo \
  --annotated-classes person --dyn-speed 0.3 0.2 0.4 --methods S2 S2r2 S2r3 --out $F/sins_v1 > $F/sins_v1.log 2>&1
echo SCOREDONE >> $F/sins_v1.log
