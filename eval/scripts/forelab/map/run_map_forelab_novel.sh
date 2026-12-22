#!/bin/bash
# NO-VELOCITY check (SINS boxes with twist 0, D and D+PD; needs the user's OK, 22/12), same runner as run_map_forelab.sh.
# ForeLab map experiment (tab:res-map, user 19/12 "Per ora lo terrei"), = run_map_v2.sh (paper A8) on ForeLab with the corrected
# extrinsics. Per sequence: GLIM alone (run_glim_map_forelab.sh) x {none, none2 (GLIM noise), v2d (SINS S2 rep 1, DYNAMIC
# only), v2dpd (DYNAMIC+PD), dynablox, lvdot (rep F, all boxes DYNAMIC, map_obstacles_from_baseline.py)}, sequential, after
# the UniMT chain (no other load). Scoring: map_eval.py (ForeLab mode: identity T_mocap_odom, all helmet tracks).
set -u
R=/home/duccio/Desktop/jo_sim_sins; cd $R; FL=bags/forelab_loq; SC=bags/final_scratch/map_forelab; RES=eval/results/forelab/map
L=$FL/map_forelab_novel.log; mkdir -p $SC/in $RES bags/dynablox_out bags/lvdot_out bags/replay
log() { echo "$(date '+%F %T') $* | df $(df -h --output=avail / | tail -1 | tr -d ' ')" >> $L; }
while pgrep -f "[c]hain_unimt_fix|[c]oda_eval|[r]escore_e4" > /dev/null; do sleep 30; done
log "=== map forelab start"
for s in moving steady; do
  q=forelab_$s; 
  [ -f $SC/in/$q/metadata.yaml ] || { rm -rf -- "$SC/in/${q:?}"; python3 eval/scripts/forelab/map/stage_glim_input.py $FL/$q $SC/in/$q > $SC/stage_$q.txt 2>&1 || { log "STAGE FAILED $q"; exit 1; }; }
  TLI=$(grep -o 'T_lidar_imu .*' $SC/stage_$q.txt | cut -d' ' -f2-); log "$q staged, T_lidar_imu $TLI"
  ln -sfn $R/$FL/lidaronly/dynabloxF_$q.bag bags/dynablox_out/dynabloxF_$q.bag; ln -sfn $R/$FL/ros1_out/lvdotF_$q.bag bags/lvdot_out/lvdotF_$q.bag
  for m in dynablox lvdot; do [ -f bags/replay/obs_${m}F_$q/metadata.yaml ] || python3 eval/map_obstacles_from_baseline.py $m $q F >> $L 2>&1 || { log "OBS FAILED $m $q"; exit 1; }; done
  scans=$(python3 -c "
from rosbags.highlevel import AnyReader; from pathlib import Path
with AnyReader([Path('$SC/in/$q')]) as r: print(sum(c.msgcount for c in r.connections if c.topic == '/velodyne_points'))")
  run() { local k; for k in 1 2; do run1 "$@"; c=$(grep "end $q $1:" $L | tail -1 | grep -o "aligned_points': [0-9]*" | grep -o '[0-9]*$'); [ "${c:-0}" -ge $((scans - 30)) ] && [ "${c:-0}" -le "$scans" ] && return
      log "WRONG COUNT $q $1: ${c:-0} of $scans scans (try $k)"; rm -rf -- "$SC/${q:?}/map_${1:?}"; done; log "INCOMPLETE twice: STOP"; exit 1; }
  run1() { local n=$1 v=$2 o=$3; [ -f $SC/$q/map_$n/metadata.yaml ] && return; log "start $q $n"
    # no other GLIM / bag process may be alive in the container (22/12: a leftover node of an aborted run doubled the map topic)
    docker exec jo_sim_sins bash -c 'pgrep -f "[g]lim_rosnode|[r]os2 bag" > /dev/null' && { log "leftover GLIM in the container: STOP"; exit 1; }
    docker exec -u ros jo_sim_sins bash -c "mkdir -p /home/ros/$SC/$q; GLIM_BAG=/home/ros/$SC/in/$q GLIM_T_LIDAR_IMU='$TLI' bash /home/ros/bags/replay/run_glim_map_forelab.sh $q $v $o /home/ros/$SC/$q/map_$n"
    log "end $q $n: $(python3 -c "
from rosbags.highlevel import AnyReader; from pathlib import Path
with AnyReader([Path('$SC/$q/map_$n')]) as r: print({c.topic: c.msgcount for c in r.connections})" 2>&1 | tail -1)"; }
  [ -f $SC/$q/map_none/metadata.yaml ] || { log "no 'none' map of $q: STOP"; exit 1; }
  python3 eval/scripts/forelab/map/obstacles_to_glim_frame.py $q $SC/$q/map_none $FL/runs/S2_$q bags/replay/glimobs_sinsnovel_$q --no-velocity >> $L 2>&1 || { log "OBS FRAME FAILED: STOP"; exit 1; }
  run v2d_novel d /home/ros/bags/replay/glimobs_sinsnovel_$q
  run v2dpd_novel dpd /home/ros/bags/replay/glimobs_sinsnovel_$q
  python3 eval/map_eval.py --seq $q --runs $(for n in none none2 v2d v2dpd dynablox lvdot v2d_novel v2dpd_novel; do echo -n "$n=$SC/$q/map_$n "; done) \
    --out $RES/map_${q}_novel.json > $RES/map_eval_${q}_novel.log 2>&1 && log "$q novel scored" || { log "MAP_EVAL FAILED $q"; exit 1; }
done
log "=== NO-VELOCITY ALL DONE"
