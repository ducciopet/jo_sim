#!/bin/bash
# Marina di Pisa street, full recording (18 min, LiDAR with an instant per point): street_v19pb (A) and street_v20ti (B = A + every sensor at its own instant), one run each, same binary
# (sins 90acd67). Alienware, 28/12, user OK to 2 runs. Starts when chain_scantime31_aw.sh ($1 = its pid) is over.
# First launch (28/12 22:32) NOT VALID: preprocessing_node died after 2 scans in both runs (scan leaf read outside the mask with the distorted front camera), and the chain said "done". Relaunched with the fix, sins d494cde;
# a run with a dead node is now a failure.
# FIXED BEFORE THE RUNS: one run each, so no profile is adopted from it. Reported: detection scores against the automatic reference (all, vehicles, people), scan age of the published tracks, and what the switches
# say they did. The reference takes its places from the scans as they are, ~43 ms before the stamp in front of the robot: B, which moves the objects to the stamp, is judged against slightly old places.
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_p32.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
while kill -0 $1 2>/dev/null; do sleep 10; done
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q d494cde || exit 1
BUILD > $L/build_p32.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; powerprofilesctl set performance
for P in street_v19pb street_v20ti; do out=/home/ros/bags/final_scratch/mdp_runs/${P}_r1
  docker exec -u ros jo_sim_sins bash -c "CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 EXTRA_TOPICS='/sins/tracker/tracks /sins/dbscan_detector/fused/detections3d /sins/dbscan_detector/lidar/detections3d /sins/dbscan_detector/front_camera/detections3d /yolo_seg_track/front_camera/detections /sins/lidar/point_time /tf_static' V2_ARGS='env:=$P camera_names:=front_camera' bash /home/ros/bags/replay/run_method.sh v2 /home/ros/bags/final_scratch/mdp_in/mdp_street /home/ros/bags/mdp/mdp_street_odom $out" > $L/street32_$P.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -q "process has died" bags/final_scratch/mdp_runs/${P}_r1_logs/det.log; } && say "$P done" || say "$P FAILED"
done
restore; say "ALL DONE"
