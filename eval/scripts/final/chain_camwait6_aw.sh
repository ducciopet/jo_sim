#!/bin/bash
# The camera is waited for while its frames keep arriving (depth_wait_while_arriving): off against on. Alienware, 31/12, user OK to 6 runs on ForeLab moving. RULE FIXED BEFORE ANY RUN.
# Fault (found by the LOQ paper session): SINS gives a scan up when the newest depth stamp is > 0.15 s before it; ForeLab depth is delivered 221 ms after its (correct) stamp, so once the queue empties the camera is lost.
# Same binaries (sins c757e74), profiles lab_v29off/on = the paper-v2 lab profile without / with the switch; 3 reps each, interleaved. In BOTH arms the depth cloud is published 40 ms later than otherwise
# (adapter cloud_delay_ms, stamp unchanged) so that the fault shows; the logic replay on the bag's arrival times predicts: off loses the camera from 371 s, on never.
#  1. FIXED = in all 3 on runs the camera is present in >= 95% of the 5 s "dbscan |" lines. Demonstration valid only if at least 2 of the 3 off runs lose it (< 95%); otherwise the fault was not reproduced and nothing is shown.
#  2. NO HARM = median and 99th percentile of the published output's latency not more than 5 ms above off, before 350 s (camera present in both); missed instants at the 24 stops not more than 5% above off, pooled.
#  Both = the switch becomes part of the development base for cameras fed late. A better stop score is reported, not required. Development evidence only; the delay is artificial, so no number of these runs goes in the paper.
cd /home/duccio/Desktop/jo_sim_sins; COMMIT=c757e74; set -- moving
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_camw.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -e bags/forelab_loq/READY ] || { say "ForeLab input not ready"; exit 1; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1; BUILD > $L/build_camw.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; powerprofilesctl set performance; F=0
quiet() { for i in $(seq 60); do read c g <<< "$(python3 eval/scripts/final/foreign_load.py --dt 5)"; [ "${c:-999}" -lt 150 ] && [ "${g:-999}" -lt 30 ] && return; sleep 10; done; say "loaded: cpu $c gpu $g"; }
yolo() { case $1 in *bytes) for c in 0 2 4 6 8; do grep -qE "cam${c}_yolo: pts=[0-9.]+ clusters=[0-9.]+ boxes=(0\.0*[1-9]|[1-9])" $1_logs/det.log || return 1; done ;; esac; }
cover() { case $1 in *forelab*) n=$(python3 -c "import yaml; print({t['topic_metadata']['name']: t['message_count'] for t in yaml.safe_load(open('$1/metadata.yaml'))['rosbag2_bagfile_information']['topics_with_message_count']}.get('/sins/tracker/tracks', 0))")
  [ ${n:-0} -ge 5845 ] || { say "$1 covers ${n:-0} of 6153 scans"; return 1; } ;; esac; }
check() { NY=; [[ $1 == *bytes ]] && NY=--no-yolo; python3 eval/scripts/final/run_sanity.py $1 $1_logs $NY > $1_logs/sanity.txt 2>&1 && yolo $1 && cover $1 && ! grep -qs "process has died" $1_logs/det.log && say "$1 done" || { say "$1 FAILED"; F=$((F+1)); [ $F -lt 3 ] || { say "3 failures, stop"; restore; exit 1; }; }; }
cam() { say "$1 camera present in $(grep 'dbscan |' $1_logs/det.log | grep -c 'front_camera: pts') of $(grep -c 'dbscan |' $1_logs/det.log) lines"; }
one() { q=bags/forelab_loq/runs/CW$2$3_forelab_moving; [ -e $q ] && { check $q; return; }; quiet
  docker exec -u ros -e PROF=lab_v29$2 -e ADAPTER_ARGS="-p cloud_delay_ms:=40.0" -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST jo_sim_sins bash /home/ros/bags/forelab_loq/run_forelab_sins.sh moving CW$2$3 > /dev/null 2>&1
  docker exec jo_sim_sins pkill -f '[i]mage_transport/republish'; check $q; cam $q; }
six() { for k in 1 2 3; do if [ $((k%2)) = 1 ]; then one $1 off $k; one $1 on $k; else one $1 on $k; one $1 off $k; fi; done; }
six $1
restore; say "ALL DONE, failures $F"
