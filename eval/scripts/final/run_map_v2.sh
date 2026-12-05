#!/bin/bash
# Paper A8 (user OK in the lab session 05/12): map experiment on paper-v2, the r9a campaign (run_map_campaign{,2}.sh) redone
# with the frozen S2 finals as the obstacle source. GLIM alone (eval/scripts/run_glim_map.sh, unchanged) per lab seq x variant:
#   none / none2   no rejection (none2 = repeat: GLIM run-to-run noise)
#   v2d / v2dpd    SINS v2 S2 rep 1 (NAS sins_final_v2/lab/<seq>_r1, /perception/tracked_dynamic_obstacles as published live),
#                  DYNAMIC only / DYNAMIC + POTENTIALLY_DYNAMIC (deployed)
#   dynablox / lvdot  final lab baseline outputs (NAS baselines_ext/<m>/lab_laptop/<m>F_<seq>.bag) via map_obstacles_from_baseline.py
# Inputs staged per seq: the benchmark bag filtered to the 3 topics GLIM reads (LiDAR, IMU, static TF) into
# bags/final_scratch/map_v2/in (NAS replay drops scans on this PC); bags/bags_benchmark and bags/replay/odom_<seq> are relative
# links (valid on host and in the container) for run_glim_map.sh / map_eval.py. Scoring (map_eval.py, host venv) after each seq's
# 6 runs, never during one. Map bags -> NAS sins_map_v2/<seq>/, verified, then the local scratch copy is removed (final_scratch,
# pre-authorised after NAS copy). Gate: run_final.sh foreign-load gate before every GLIM run. Resumable.
# usage: nohup setsid bash eval/scripts/final/run_map_v2.sh < /dev/null > eval/results/final_v2/map/campaign.log 2>&1 & disown
cd $(dirname $0)/../../..
R=$PWD; PY=$HOME/.venvs/sins_eval/bin/python; NAS=/mnt/nas-imperatore/datasets_SINS/derived; NC=/mnt/nas/datasets_SINS/derived
SC=bags/final_scratch/map_v2; NO=$NAS/sins_map_v2; RES=eval/results/final_v2/map; GATE_MAX=${GATE_MAX:-1800}
mkdir -p $SC/in $NO $RES bags/lvdot_out
[ -e bags/bags_benchmark ] || ln -s final_scratch/map_v2/in bags/bags_benchmark
FL="python3 eval/scripts/final/foreign_load.py --dt 5"
gate() { local t0=$(date +%s) ok=0; while [ $ok -lt 4 ]; do
  read c g <<< "$($FL)"; if [ "${c:-999}" -lt 150 ] && [ "${g:-999}" -lt 30 ]; then ok=$((ok+1)); else ok=0; fi
  [ $(( $(date +%s) - t0 )) -ge $GATE_MAX ] && { echo loaded; return; }; [ $ok -lt 4 ] && sleep 25; done; echo quiet; }
guard() { [ $(df -B1G --output=avail / | tail -1) -lt 3 ] && { echo "DISK < 3 GB, stop"; exit 1; }; }
DX="docker exec -u ros jo_sim_sins bash -c"
for s in 1942 1945 1947 1949 1950 1952; do
  q=20260519_$s; [ -f $RES/map_v2_$q.json ] && { echo "$(date +%T) $q done"; continue; }
  guard
  [ -e bags/replay/odom_$q ] || ln -s ../lab_qualisys/odom_$q bags/replay/odom_$q
  # 1. inputs
  if [ ! -f $SC/in/duccio_test_${q}_0/metadata.yaml ]; then
    rm -rf $SC/in/duccio_test_${q}_0
    printf 'output_bags:\n- uri: /home/ros/%s/in/duccio_test_%s_0\n  storage_id: mcap\n  topics: [/velodyne_points, /imu/data, /tf_static]\n' $SC $q > $SC/conv_$q.yaml
    $DX "source /opt/ros/jazzy/setup.bash; ros2 bag convert -i $NC/lab_qualisys/bags_benchmark/duccio_test_${q}_0 -o /home/ros/$SC/conv_$q.yaml" \
      || { echo "convert FAILED $q"; exit 1; }
  fi
  [ -d $SC/S2_$q ] || rsync -a $NAS/sins_final_v2/lab/${q}_r1/S2_$q $SC/
  for m in dynablox lvdot; do
    ln -sfn $NAS/baselines_ext/$m/lab_laptop/${m}F_$q.bag bags/${m}_out/${m}F_$q.bag
    [ -f bags/replay/obs_${m}F_$q/metadata.yaml ] || $PY eval/map_obstacles_from_baseline.py $m $q F || { echo "obs FAILED $m $q"; exit 1; }
  done
  # 2. GLIM runs (sequential, never two at once)
  run() { local n=$1 v=$2 o=$3; [ -f $SC/$q/map_$n/metadata.yaml ] && return; local g=$(gate); powerprofilesctl set performance
    echo "$(date +%T) $q $n gate=$g load=$(cut -d' ' -f1-3 /proc/loadavg)"
    $DX "mkdir -p /home/ros/$SC/$q; bash /home/ros/bags/replay/run_glim_map.sh $q $v $o /home/ros/$SC/$q/map_$n" ;   # = eval/scripts copy (diffed)
    echo "$g $(cut -d' ' -f1-3 /proc/loadavg)" > $SC/$q/map_${n}_gate.txt; }
  run none none -
  run none2 none -
  run v2d d /home/ros/$SC/S2_$q
  run v2dpd dpd /home/ros/$SC/S2_$q
  run dynablox dpd /home/ros/bags/replay/obs_dynabloxF_$q
  run lvdot dpd /home/ros/bags/replay/obs_lvdotF_$q
  powerprofilesctl set balanced
  # 3. score (host), 4. archive
  $PY eval/map_eval.py --seq $q --runs $(for n in none none2 v2d v2dpd dynablox lvdot; do echo -n "$n=$SC/$q/map_$n "; done) \
    --out $RES/map_v2_$q.json > $RES/map_eval_$q.log 2>&1 || { echo "map_eval FAILED $q"; exit 1; }
  rsync -a $SC/$q/ $NO/$q/ && diff -rq $SC/$q $NO/$q > /dev/null && rm -rf $SC/$q $SC/in/duccio_test_${q}_0 $SC/S2_$q || echo "NAS copy NOT verified $q, local kept"
  echo "$(date +%T) $q scored + archived"
done
powerprofilesctl set balanced
echo "$(date +%T) map v2 campaign complete"
