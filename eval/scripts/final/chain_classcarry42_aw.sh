#!/bin/bash
# A class leaves the images only if the camera confirmed it in 3 scans (track_class_carry_min_seen 3): off against on, complete runs. Alienware, 2/1/2027, user OK to 42 runs. RULE FIXED BEFORE ANY RUN.
# Same binaries (sins v10-vehbox, commit below). Interleaved, order swapped.
#  6 runs on ForeLab moving, 3 reps: CC off = lab_v29on, on = lab_v31cc = the same + the switch.
#  36 runs on CODa, windows with corrected instants (_t), 1 rep, 9 dev + 9 of sequences 2/3/18: CA = coda_v26io, CB = coda_v29cc = the same + the switch.
# Known beforehand, tracker-only replays (results/dev/class_carry_2jan): ForeLab, 12 recordings, PD on nobody 11125 -> 7562, missed 3008 -> 2962; CODa dev 3949 -> 3941, 2/3/18 4723 -> 4718 (moving only 4381 -> 4396).
#  ForeLab runs differ too much from each other for the missed stops (off alone 170 to 297 per run on 1/1): the missed stops, with and without stops 8 and 16, are judged by replaying the 6 new recordings through the tracker with the switch off and on. The complete runs themselves judge the rest.
#  NO HARM = new recordings replayed: missed not above off. Complete runs, ForeLab pooled: dynamic on nobody and PD on moving people not more than 5% above off. CODa (e4, grid scans): errors not more than 0.5% above off, full and moving only, dev and 2/3/18 separately.
#  ADOPTED (development base) = no harm AND PD on nobody at least 5% lower both in the complete ForeLab runs and in the replays. REJECTED = any harm limit exceeded. Otherwise OPEN: stays off.
#  The pooled missed stops of the complete runs are reported whatever they are.
#  A ForeLab run counts only with >= 95% of the scans and the camera in >= 95% of the 5 s lines. Development evidence only.
COMMIT=fa76fb20d0571d58c3ebb69a408bde19f98ac48e
cd /home/duccio/Desktop/jo_sim_sins; L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_cc.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -e bags/forelab_loq/READY ] && [ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1; BUILD > $L/build_cc.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; powerprofilesctl set performance; F=0
quiet() { for i in $(seq 60); do read c g <<< "$(python3 eval/scripts/final/foreign_load.py --dt 5)"; [ "${c:-999}" -lt 150 ] && [ "${g:-999}" -lt 30 ] && return; sleep 10; done; say "loaded: cpu $c gpu $g"; }
fail() { say "$1 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }
fl() { q=bags/forelab_loq/runs/CC$1$2_forelab_moving; [ -e $q ] && { say "$q exists, not touched"; return; }; quiet; P=lab_v29on; [ $1 = on ] && P=lab_v31cc
  docker exec -u ros -e PROF=$P -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST jo_sim_sins bash /home/ros/bags/forelab_loq/run_forelab_sins.sh moving CC$1$2 > /dev/null 2>&1
  docker exec jo_sim_sins pkill -f '[i]mage_transport/republish'
  n=$(python3 -c "import yaml; print({t['topic_metadata']['name']: t['message_count'] for t in yaml.safe_load(open('$q/metadata.yaml'))['rosbag2_bagfile_information']['topics_with_message_count']}.get('/sins/tracker/tracks', 0))")
  a=$(grep 'dbscan |' ${q}_logs/det.log | grep -c 'front_camera: pts'); b=$(grep -c 'dbscan |' ${q}_logs/det.log); say "$q scans ${n:-0} of 6153, camera in $a of $b lines"
  python3 eval/scripts/final/run_sanity.py $q ${q}_logs > ${q}_logs/sanity.txt 2>&1 && [ ${n:-0} -ge 5845 ] && [ $((a*100)) -ge $((b*95)) ] && ! grep -qs "process has died" ${q}_logs/det.log && say "$q done" || fail $q; }
fl off 1; fl on 1; fl on 2; fl off 2; fl off 3; fl on 3
D=/home/duccio/datasets_SINS; O=$D/derived/sins_final/dev/classcarry42_aw/coda; export DRY=0 STEREO_TC=1 NOSCORE=1; : > $L/classcarry42_runs.log
one() { a=$1; w=$2; it=${w/_/_t}; P=coda_v26io; [ $a = CB ] && P=coda_v29cc; quiet
  NASROOT=$D/derived/inputs30_root PROF=$P TAG=$a REPS=1 NO=$O/$a RES=/tmp/unused_cc \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/classcarry42_runs.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -rqs "process has died" $O/$a/${it}_r1/*_logs/det.log; } && say "$a $it done" || fail "$a $it"; }
n=0
for w in 10_3 2_1 0_1 3_1 10_1 18_1 0_2 2_2 10_2 3_2 0_3 18_2 10_4 2_3 16_1 18_3 10_5 2_4; do n=$((n+1)); if [ $((n%2)) = 1 ]; then one CA $w; one CB $w; else one CB $w; one CA $w; fi; done
restore; say "ALL DONE, failures $F"
