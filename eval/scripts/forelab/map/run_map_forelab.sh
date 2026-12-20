#!/bin/bash
# ForeLab map experiment (tab:res-map, user 19/12 "Per ora lo terrei"), = run_map_v2.sh (paper A8) on ForeLab with the corrected
# extrinsics. Per sequence: GLIM alone (run_glim_map_forelab.sh) x {none, none2 (GLIM noise), v2d (SINS S2 rep 1, DYNAMIC
# only), v2dpd (DYNAMIC+PD), dynablox, lvdot (rep F, all boxes DYNAMIC, map_obstacles_from_baseline.py)}, sequential, after
# the UniMT chain (no other load). Scoring: map_eval.py (ForeLab mode: identity T_mocap_odom, all helmet tracks).
set -u
R=/home/duccio/Desktop/jo_sim_sins; cd $R; FL=bags/forelab_loq; SC=bags/final_scratch/map_forelab; RES=eval/results/forelab/map
L=$FL/map_forelab.log; mkdir -p $SC/in $RES bags/dynablox_out bags/lvdot_out bags/replay
log() { echo "$(date '+%F %T') $* | df $(df -h --output=avail / | tail -1 | tr -d ' ')" >> $L; }
while pgrep -f "[c]hain_unimt_fix|[c]oda_eval.py" > /dev/null; do sleep 30; done
log "=== map forelab start"
for s in moving steady; do
  q=forelab_$s; [ -f $RES/map_$q.json ] && { log "$q done"; continue; }
  [ -f $SC/in/$q/metadata.yaml ] || { rm -rf -- "$SC/in/${q:?}"; python3 eval/scripts/forelab/map/stage_glim_input.py $FL/$q $SC/in/$q > $SC/stage_$q.txt 2>&1 || { log "STAGE FAILED $q"; exit 1; }; }
  TLI=$(grep -o 'T_lidar_imu .*' $SC/stage_$q.txt | cut -d' ' -f2-); log "$q staged, T_lidar_imu $TLI"
  ln -sfn $R/$FL/lidaronly/dynabloxF_$q.bag bags/dynablox_out/dynabloxF_$q.bag; ln -sfn $R/$FL/ros1_out/lvdotF_$q.bag bags/lvdot_out/lvdotF_$q.bag
  for m in dynablox lvdot; do [ -f bags/replay/obs_${m}F_$q/metadata.yaml ] || python3 eval/map_obstacles_from_baseline.py $m $q F >> $L 2>&1 || { log "OBS FAILED $m $q"; exit 1; }; done
  run() { local n=$1 v=$2 o=$3; [ -f $SC/$q/map_$n/metadata.yaml ] && return; log "start $q $n"
    docker exec -u ros jo_sim_sins bash -c "mkdir -p /home/ros/$SC/$q; GLIM_BAG=/home/ros/$SC/in/$q GLIM_T_LIDAR_IMU='$TLI' bash /home/ros/bags/replay/run_glim_map_forelab.sh $q $v $o /home/ros/$SC/$q/map_$n"
    log "end $q $n: $(python3 -c "
from rosbags.highlevel import AnyReader; from pathlib import Path
with AnyReader([Path('$SC/$q/map_$n')]) as r: print({c.topic: c.msgcount for c in r.connections})" 2>&1 | tail -1)"; }
  run none none -
  grep -q "end $q none: {.*aligned_points': [1-9]" $L || { log "GLIM produced no map on $q: STOP"; exit 1; }
  run none2 none -
  run v2d d /home/ros/$FL/runs/S2_$q
  run v2dpd dpd /home/ros/$FL/runs/S2_$q
  run dynablox dpd /home/ros/bags/replay/obs_dynabloxF_$q
  run lvdot dpd /home/ros/bags/replay/obs_lvdotF_$q
  python3 eval/map_eval.py --seq $q --runs $(for n in none none2 v2d v2dpd dynablox lvdot; do echo -n "$n=$SC/$q/map_$n "; done) \
    --out $RES/map_$q.json > $RES/map_eval_$q.log 2>&1 && log "$q scored: $(grep -c ghost $RES/map_eval_$q.log) rows" || { log "MAP_EVAL FAILED $q"; exit 1; }
done
log "=== MAP FORELAB ALL DONE"
