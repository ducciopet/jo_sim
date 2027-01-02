#!/bin/bash
# Natural motion lifts the disocclusion check (track_disocclusion_natural_lift): off against on, complete runs. Alienware, 1/1/2027, user OK to 42 runs. RULE FIXED BEFORE ANY RUN.
# Same binaries (snapshot dab57beaca376d3f331ec30563fc416cc3c5a3d0 = sins v10-vehbox 9a286a8 + the switch and its two profiles). Interleaved, order swapped.
#  6 runs on ForeLab moving, 3 reps: NL off = lab_v29on (paper-v2 lab profile + the camera wait), on = lab_v30nl = the same + the switch.
#  36 runs on CODa, windows with corrected instants (_t), 1 rep, 9 dev + 9 of sequences 2/3/18: NA = coda_v26io, NB = coda_v28nl = the same + the switch.
# Known beforehand, tracker-only replays: ForeLab missed 1393 -> 1334 (1044 -> 985 without stops 8 and 16), PD on nobody equal; CODa dev 3949 -> 3922, 2/3/18 4723 -> 4704 (e4 errors).
#  NO HARM = ForeLab pooled: missed at the stops not above off, with and without stops 8 and 16; dynamic on nobody, PD on nobody, PD on moving people not more than 5% above off. CODa (e4, grid scans): errors not more than 0.5% above off, full and moving only, dev and 2/3/18 separately.
#  ADOPTED (development base) = no harm AND missed without stops 8 and 16 below off AND CODa errors of the 18 windows together below off.
#  REJECTED = any CODa or ForeLab harm limit exceeded. Otherwise (no harm, no gain) OPEN: stays off.
#  A ForeLab run counts only with >= 95% of the scans and the camera in >= 95% of the 5 s lines. Development evidence only.
COMMIT=dab57beaca376d3f331ec30563fc416cc3c5a3d0
cd /home/duccio/Desktop/jo_sim_sins; L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_nl.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -e bags/forelab_loq/READY ] && [ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1; BUILD > $L/build_nl.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; powerprofilesctl set performance; F=0
quiet() { for i in $(seq 60); do read c g <<< "$(python3 eval/scripts/final/foreign_load.py --dt 5)"; [ "${c:-999}" -lt 150 ] && [ "${g:-999}" -lt 30 ] && return; sleep 10; done; say "loaded: cpu $c gpu $g"; }
fail() { say "$1 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }
fl() { q=bags/forelab_loq/runs/NL$1$2_forelab_moving; [ -e $q ] && { say "$q exists, not touched"; return; }; quiet; P=lab_v29on; [ $1 = on ] && P=lab_v30nl
  docker exec -u ros -e PROF=$P -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST jo_sim_sins bash /home/ros/bags/forelab_loq/run_forelab_sins.sh moving NL$1$2 > /dev/null 2>&1
  docker exec jo_sim_sins pkill -f '[i]mage_transport/republish'
  n=$(python3 -c "import yaml; print({t['topic_metadata']['name']: t['message_count'] for t in yaml.safe_load(open('$q/metadata.yaml'))['rosbag2_bagfile_information']['topics_with_message_count']}.get('/sins/tracker/tracks', 0))")
  a=$(grep 'dbscan |' ${q}_logs/det.log | grep -c 'front_camera: pts'); b=$(grep -c 'dbscan |' ${q}_logs/det.log); say "$q scans ${n:-0} of 6153, camera in $a of $b lines"
  python3 eval/scripts/final/run_sanity.py $q ${q}_logs > ${q}_logs/sanity.txt 2>&1 && [ ${n:-0} -ge 5845 ] && [ $((a*100)) -ge $((b*95)) ] && ! grep -qs "process has died" ${q}_logs/det.log && say "$q done" || fail $q; }
fl off 1; fl on 1; fl on 2; fl off 2; fl off 3; fl on 3
D=/home/duccio/datasets_SINS; O=$D/derived/sins_final/dev/natlift42_aw/coda; export DRY=0 STEREO_TC=1 NOSCORE=1; : > $L/natlift42_runs.log
one() { a=$1; w=$2; it=${w/_/_t}; P=coda_v26io; [ $a = NB ] && P=coda_v28nl; quiet
  NASROOT=$D/derived/inputs30_root PROF=$P TAG=$a REPS=1 NO=$O/$a RES=/tmp/unused_nl \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/natlift42_runs.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -rqs "process has died" $O/$a/${it}_r1/*_logs/det.log; } && say "$a $it done" || fail "$a $it"; }
n=0
for w in 10_3 2_1 0_1 3_1 10_1 18_1 0_2 2_2 10_2 3_2 0_3 18_2 10_4 2_3 16_1 18_3 10_5 2_4; do n=$((n+1)); if [ $((n%2)) = 1 ]; then one NA $w; one NB $w; else one NB $w; one NA $w; fi; done
restore; say "ALL DONE, failures $F"
