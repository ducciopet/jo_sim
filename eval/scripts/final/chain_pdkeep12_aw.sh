#!/bin/bash
# PD earned by walking kept when the class is lost (track_motion_pd_through_class): off against on. Alienware, 31/12, user OK to 12 runs. RULE FIXED BEFORE ANY RUN.
# Same binaries (sins 2a01e3e); profiles = paper-v2's own lab and JRDB profiles without / with the switch (lab_v28off/on, jrdb_v28off/on). 3 reps each, interleaved, order swapped every rep.
#  6 runs on JRDB bytes-cafe (development, 23 stops), then 6 on ForeLab moving (development, 24 stops). ForeLab steady and the clean JRDB sequences are not touched.
#  0. The stop script reproduces the LOQ's check values on its three stored paper-v2 runs (24 stops, missed 1019 of 3261); then the off runs are compared with them per stop, before the on runs are read (they differ in SINS version AND machine).
#  1. ForeLab moving decides. KEPT = missed person-instants from 1 s after the stop fall in the pooled 3 reps, also with stops 8 and 16 (the unstable ones) left out, AND PD on moving agents and PD on nobody rise by no more than 5% each.
#     Fall only from stops 8 and 16 = OPEN, more reps. No fall, or a rise beyond 5% = NOT KEPT.
#  2. bytes can only veto: missed instants at the stops higher than off by more than 5%, or PD on moving / on nobody more than 5% higher = OPEN at best. A gain there is reported, not counted for 1.
#  12:21, before any score: the chain had stopped on a false alarm, the JRDB runner does not record the YOLO topics that run_sanity.py asks for. bytes is now checked with --no-yolo plus boxes > 0 for each of the 5 cameras in det.log; the 3 runs already made pass and are kept. '45 stops' is the count with the LOQ's definition (23 was count_stops_gt.py's).
#  Not sealed data and a stop definition chosen after paper-v2's results: development evidence only.
#  15:35, off against LOQ read (step 0), the on runs never scored: the first 6 ForeLab runs are INVALID (runs_invalid_subnet_31dec). The container's own ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET put the traffic on the WiFi and the
#  bag played at 1/10 of real speed (63-71 of 620 s covered; run_sanity.py does not look at coverage). Same 6 runs repeated with domain 77 on LOCALHOST, the depth republisher closed after each, and tracks >= 95% of the 6153 scans required. Rule unchanged.
cd /home/duccio/Desktop/jo_sim_sins; COMMIT=2a01e3e   # usage: chain_pdkeep12_aw.sh <bytes|moving> (split at 12:21: the ForeLab copy is slow)
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_pdk.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ $1 = bytes ] || [ $1 = moving -a -e bags/forelab_loq/READY ] || { say "ForeLab input not ready"; exit 1; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1; BUILD > $L/build_pdk.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; powerprofilesctl set performance; F=0
quiet() { for i in $(seq 60); do read c g <<< "$(python3 eval/scripts/final/foreign_load.py --dt 5)"; [ "${c:-999}" -lt 150 ] && [ "${g:-999}" -lt 30 ] && return; sleep 10; done; say "loaded: cpu $c gpu $g"; }
yolo() { case $1 in *bytes) for c in 0 2 4 6 8; do grep -qE "cam${c}_yolo: pts=[0-9.]+ clusters=[0-9.]+ boxes=(0\.0*[1-9]|[1-9])" $1_logs/det.log || return 1; done ;; esac; }
cover() { case $1 in *forelab*) n=$(python3 -c "import yaml; print({t['topic_metadata']['name']: t['message_count'] for t in yaml.safe_load(open('$1/metadata.yaml'))['rosbag2_bagfile_information']['topics_with_message_count']}.get('/sins/tracker/tracks', 0))")
  [ ${n:-0} -ge 5845 ] || { say "$1 covers ${n:-0} of 6153 scans"; return 1; } ;; esac; }
check() { NY=; [[ $1 == *bytes ]] && NY=--no-yolo; python3 eval/scripts/final/run_sanity.py $1 $1_logs $NY > $1_logs/sanity.txt 2>&1 && yolo $1 && cover $1 && ! grep -qs "process has died" $1_logs/det.log && say "$1 done" || { say "$1 FAILED"; F=$((F+1)); [ $F -lt 3 ] || { say "3 failures, stop"; restore; exit 1; }; }; }
one() { for q in bags/jrdb/runs/PD$2$3_v2_jrdb_$1 bags/forelab_loq/runs/PD$2$3_forelab_$1; do [ -e $q ] && { check $q; return; }; done; quiet; if [ $1 = bytes ]; then docker exec -u ros jo_sim_sins bash -c "JRDB_ENV=jrdb_v28$2 TAG=PD$2$3 bash /home/ros/bags/replay/run_jrdb.sh bytes" > /dev/null 2>&1; check bags/jrdb/runs/PD$2$3_v2_jrdb_bytes
  else docker exec -u ros -e PROF=lab_v28$2 -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST jo_sim_sins bash /home/ros/bags/forelab_loq/run_forelab_sins.sh moving PD$2$3 > /dev/null 2>&1; docker exec jo_sim_sins pkill -f '[i]mage_transport/republish'; check bags/forelab_loq/runs/PD$2$3_forelab_moving; fi; }
six() { for k in 1 2 3; do if [ $((k%2)) = 1 ]; then one $1 off $k; one $1 on $k; else one $1 on $k; one $1 off $k; fi; done; }
six $1
restore; say "ALL DONE, failures $F"
