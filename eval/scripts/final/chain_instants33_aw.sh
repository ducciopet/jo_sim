#!/bin/bash
# Sensor instants, second design (sins 2669e6b): the LiDAR object stays where it was measured, camera objects are brought to its instant, only the published box goes to the stamp. Alienware, 29/12, user OK to 20 runs.
# CODa: coda_v19pb (A) against coda_v21cl (B), 9 dev windows WITH THE SCANS AT THEIR TRUE INSTANT (scan80_root: on the original ones the annotations too are 80 ms late), one rep, interleaved, order swapped.
# Street: street_v19pb (A) against street_v21cl (B), Marina di Pisa with the front camera's messages arriving 40 ms after their stamp (retime_cameras.py; as recorded they arrive ~150 ms late and never count).
# FIXED BEFORE THE RUNS. CODa: B passes on dev only with fewer e4 errors (full) in at least 7 of 9 windows and in the sum; even then not adopted before the unseen windows. Street: B "loses nothing" if its errors
# (all agents, reference at its own instant = stamp - 43 ms) are not above A's; scores with the reference as it is are reported too. A run with a dead node is a failure.
COMMIT=2669e6b
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_p33.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1
BUILD > $L/build_p33.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; D=/home/duccio/datasets_SINS; O=$D/derived/sins_final/dev/instants33_aw/coda
export DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/instants33_runs.log; F=0
fail() { say "$1 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }
one() { a=$1; it=$2; P=coda_v19pb; [ $a = CL ] && P=coda_v21cl
  NASROOT=$D/derived/scan80_root PROF=$P TAG=$a REPS=1 NO=$O/$a RES=/tmp/unused_p33 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/instants33_runs.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -rqs "process has died" $O/$a/${it}_r1/*_logs/det.log; } && say "$a $it done" || fail "$a $it"; }
n=0
for w in 10_s3 0_s1 10_s1 0_s2 10_s2 0_s3 10_s4 16_s1 10_s5; do n=$((n+1)); if [ $((n%2)) = 1 ]; then one PB $w; one CL $w; else one CL $w; one PB $w; fi; done
for P in street_v19pb street_v21cl; do R=bags/final_scratch/mdp_runs/${P}_t40
  docker exec -u ros jo_sim_sins bash -c "CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 EXTRA_TOPICS='/sins/tracker/tracks /sins/dbscan_detector/fused/detections3d /sins/dbscan_detector/lidar/detections3d /sins/dbscan_detector/front_camera/detections3d /yolo_seg_track/front_camera/detections /sins/lidar/point_time /tf_static' V2_ARGS='env:=$P camera_names:=front_camera' bash /home/ros/bags/replay/run_method.sh v2 /home/ros/bags/final_scratch/mdp_in/retimed40 /home/ros/bags/mdp/mdp_street_odom /home/ros/$R" > $L/instants33_$P.log 2>&1; rc=$?
  { [ $rc = 0 ] && [ -e $R/metadata.yaml ] && ! grep -q "process has died" ${R}_logs/det.log; } && say "$P done" || fail "$P"
done
restore; say "ALL DONE, failures $F"
