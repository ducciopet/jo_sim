# first test
# in container: rep3.sh <run>: three copies of the new tracker, off, R, RH, on the same recorded messages
O=/fl; S=$SCR; R=/bagsfl/runs/$1; o=$O/ab6/$1; rm -rf $o; mkdir -p $o
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$S/occ/cdds.xml HOME=/tmp
python3 $S/mv/replay_points.py $R /bagsfl/forelab_moving $O/calib.json /tmp/in > $o/points.log 2>&1 || { cat $o/points.log; exit 1; }
P=""; T() { n=$1; shift; $O/tracker_ret --ros-args -r __node:=tracker_node --params-file $S/sins_occ/cfg/lab_v29off/tracker.yaml -p use_sim_time:=true -p "camera_names:=[front_camera]" -p yolo2d_topic_template:=/yolo_seg_track/{camera}/detections -p track_points_by_box:=true -p track_debug_csv:=$o/$n.csv "$@" -r /sins/tracker/tracks:=/$n/tracks -r /sins/tracker/tracks_markers:=/$n/markers -r /perception/tracked_dynamic_obstacles:=/$n/tracked_dynamic_obstacles > $o/$n.log 2>&1 & P="$P $!"; }
T off; T R -p track_return_not_where_stood:=true; T RH -p track_return_not_where_stood:=true -p track_class_doubt_low_return:=true
sleep 2; for n in off R RH; do ros2 bag record --use-sim-time -o $o/bag_$n -s mcap /$n/tracks /$n/tracked_dynamic_obstacles > $o/rec_$n 2>&1 & eval r_$n=$!; done; sleep 3
ros2 bag play -i /tmp/in -i /bagsfl/forelab_moving --clock 1000 --rate 3 --topics /sins/dbscan_detector/fused/detections3d /sins/dbscan_detector/fused/points_by_box /tf /tf_static /odometry/filtered /yolo_seg_track/front_camera/detections /front_camera/camera/color/camera_info > $o/play 2>&1
sleep 1; for r in $r_off $r_R $r_RH; do pkill -TERM -P $r; kill -TERM $r; done; for i in $(seq 40); do [ -e $o/bag_off/metadata.yaml ] && [ -e $o/bag_R/metadata.yaml ] && [ -e $o/bag_RH/metadata.yaml ] && break; sleep 0.5; done; kill -INT $P; sleep 1; chown -R 1000:1000 $O/ab6; echo "$1 done $(wc -l < $o/off.csv) $(wc -l < $o/R.csv) $(wc -l < $o/RH.csv)"
cd ~/Desktop/jo_sim_sins; S=/tmp/claude-1000/s/993982150894/scratchpad; O=$HOME/sins_scratch/flreplay; D=eval/results/dev/class_after_absence_1jan; R="PDoff1 PDoff2 PDoff3 CWon1 CWon2 CWon3"
for r in $R; do nice bash $O/go6.sh ${r}_forelab_moving > $O/ab6_$r.out 2>&1 & sleep 1; done; sleep 60; uptime; free -g | sed -n 2p; wait; cat $O/ab6_*.out
for r in $R; do cmp $O/ab6/${r}_forelab_moving/off.csv $O/ab3/${r}_forelab_moving/off.csv && echo "$r off identical"; for a in off R RH; do echo -n "$a scans $(cut -d, -f1 $O/ab6/${r}_forelab_moving/$a.csv | sort -u | wc -l) "; done; echo; done
b(){ x=""; for r in $R; do x="$x,$O/ab6/${r}_forelab_moving/$1"; done; echo ${x#,}; }; A="off=$(b bag_off) R=$(b bag_R) RH=$(b bag_RH)"
bash $S/mv/ev.sh "python3 eval/scripts/forelab/stops_score.py moving $D/stops.json $A" > $D/stops.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/nobody_boxes.py $A" > $D/nobody.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/walking_people.py $A" > $D/walking.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/pd_on_nobody.py off=$(b off.csv) R=$(b R.csv) RH=$(b RH.csv)" > $D/pd_on_nobody.txt 2>&1 &
wait; for f in stops nobody walking pd_on_nobody; do echo "== $f"; head -45 $D/$f.txt; done
for r in $R; do for a in R RH; do echo "$r $a $(grep -h 'return:' $O/ab6/${r}_forelab_moving/$a.log | tail -1 | sed 's/.*return://')"; done; done
# second test
# in container: rep3.sh <run>: three copies of the new tracker, RI, RHI, RHIV, on the same recorded messages
O=/fl; S=$SCR; R=/bagsfl/runs/$1; o=$O/ab7/$1; rm -rf $o; mkdir -p $o
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$S/occ/cdds.xml HOME=/tmp
python3 $S/mv/replay_points.py $R /bagsfl/forelab_moving $O/calib.json /tmp/in > $o/points.log 2>&1 || { cat $o/points.log; exit 1; }
P=""; T() { n=$1; shift; $O/tracker_ret2 --ros-args -r __node:=tracker_node --params-file $S/sins_occ/cfg/lab_v29off/tracker.yaml -p use_sim_time:=true -p "camera_names:=[front_camera]" -p yolo2d_topic_template:=/yolo_seg_track/{camera}/detections -p track_points_by_box:=true -p track_debug_csv:=$o/$n.csv "$@" -r /sins/tracker/tracks:=/$n/tracks -r /sins/tracker/tracks_markers:=/$n/markers -r /perception/tracked_dynamic_obstacles:=/$n/tracked_dynamic_obstacles > $o/$n.log 2>&1 & P="$P $!"; }
T RI -p track_return_not_where_stood:=true -p track_inherit_motion_class:=true; T RHI -p track_return_not_where_stood:=true -p track_inherit_motion_class:=true -p track_class_doubt_low_return:=true; T RHIV -p track_return_not_where_stood:=true -p track_inherit_motion_class:=true -p track_class_doubt_low_return:=true -p track_kf_constant_velocity:=true
sleep 2; for n in RI RHI RHIV; do ros2 bag record --use-sim-time -o $o/bag_$n -s mcap /$n/tracks /$n/tracked_dynamic_obstacles > $o/rec_$n 2>&1 & eval r_$n=$!; done; sleep 3
ros2 bag play -i /tmp/in -i /bagsfl/forelab_moving --clock 1000 --rate 3 --topics /sins/dbscan_detector/fused/detections3d /sins/dbscan_detector/fused/points_by_box /tf /tf_static /odometry/filtered /yolo_seg_track/front_camera/detections /front_camera/camera/color/camera_info > $o/play 2>&1
sleep 1; for r in $r_RI $r_RHI $r_RHIV; do pkill -TERM -P $r; kill -TERM $r; done; for i in $(seq 40); do [ -e $o/bag_RI/metadata.yaml ] && [ -e $o/bag_RHI/metadata.yaml ] && [ -e $o/bag_RHIV/metadata.yaml ] && break; sleep 0.5; done; kill -INT $P; sleep 1; chown -R 1000:1000 $O/ab7; echo "$1 done $(wc -l < $o/RI.csv) $(wc -l < $o/RHI.csv) $(wc -l < $o/RHIV.csv)"
# CODa
S=/tmp/claude-1000/s/993982150894/scratchpad; W=$1; C=$2; o=/out/$W; H=$HOME_DS/derived; D=$H/$3/derived/coda_windows; RR=$H/sins_final/dev/inputs36_aw/coda/IB
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST CYCLONEDDS_URI=file://$S/occ/cdds.xml HOME=/tmp; rm -rf $o; mkdir -p $o; X=$D/coda${W}_stereo; [[ $W == 10_* ]] && X=${X}_tc; P=""
python3 $S/pose/make1.py $RR/${W}_r1/IB_v2_coda$W $RR/${W}_r1/IB_v2_coda$W $D/coda$W $D/coda${W}_gt.json /tmp/in > $o/make.log 2>&1 || exit 1
T() { $2 --ros-args -r __node:=tracker_node --params-file $S/sins_occ/cfg/$3/tracker.yaml -p use_sim_time:=true $4 -p "camera_names:=$C" -p yolo2d_topic_template:=/yolo_seg_track/{camera}/detections -r /sins/dbscan_detector/fused/detections3d:=/in_none/det -r /sins/dbscan_detector/fused/points_by_box:=/in_none/pts -r /sins/tracker/tracks:=/$1/tracks -r /sins/tracker/tracks_markers:=/$1/markers -r /perception/tracked_dynamic_obstacles:=/$1/obstacles > $o/$1.log 2>&1 & P="$P $!"; }
T old $S/occ/b/tracker_node coda_v26io; T off /out/tracker_ret2 coda_v26io; T R /out/tracker_ret2 coda_v26io "-p track_return_not_where_stood:=true"; T RH /out/tracker_ret2 coda_v26io "-p track_return_not_where_stood:=true -p track_class_doubt_low_return:=true"
$S/occ/b/preprocessing_node --ros-args --params-file $S/sins_occ/cfg/coda_v26io/preprocessing.yaml -p use_sim_time:=true -p calibration_enabled:=false -p "camera_names:=$C" > $o/pp.log 2>&1 & P="$P $!"
sleep 3; setsid ros2 bag record --use-sim-time -o $o/bag -s mcap $(for k in old off R RH; do echo /$k/obstacles /$k/tracks; done) > $o/rec 2>&1 & r=$!; sleep 3
timeout -k 3 150 ros2 bag play -i /tmp/in -i $D/coda$W -i $X --clock 1000 --topics /velodyne_points /in_none/det /in_none/pts /tf /tf_static /odometry/filtered /yolo_seg_track/front_camera/detections /yolo_seg_track/stereo_camera/detections /front_camera/camera/color/camera_info /stereo_camera/camera/color/camera_info > $o/play 2>&1
sleep 1; kill -TERM $r; for i in $(seq 30); do [ -e $o/bag/metadata.yaml ] && break; sleep 0.5; done; kill -INT $P; sleep 1; chown -R 1000:1000 /out/$W
cd ~/Desktop/jo_sim_sins; S=/tmp/claude-1000/s/993982150894/scratchpad; D=$HOME/datasets_SINS
one() { w=$1; c="[stereo_camera]"; case $w in 0_*|10_*) c="[front_camera, stereo_camera]";; esac
docker run --rm --network none -e HOME_DS=$D -v jo_sim_sins_ros_install:/home/ros/local_install:ro -v jo_sim_sins_ros_build:/home/ros/build:ro -v $S:$S:ro -v /home/duccio/sins_scratch/codaret:/out -v $D:$D:ro -v $PWD/jo_msgs:/home/ros/src/jo_msgs:ro --entrypoint bash jo-sim_sins:latest /out/rep.sh $w "$c" inputs30_root; tail -1 /home/duccio/sins_scratch/codaret/$w/make.log; }
export -f one; export S D; printf '%s\n' "$@" | xargs -P ${NP:-5} -I{} bash -c 'one {}'
