# in container: rep.sh <run bag> <window> <out> <cams>: old binary v14, new binary v14 (off), new binary v15 (on), one preprocessing_node (new)
S=/tmp/claude-1000/s/993982150894/scratchpad; R=$1; W=$2; o=$S/fb/$OUT/$3; C=$4
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST CYCLONEDDS_URI=file://$S/occ/cdds.xml; rm -rf $o; mkdir -p $o
D=$HOME_DS/derived/coda_windows; [ -d $D/coda$W ] && B="-i $D/coda$W"; X=$D/coda${W}_stereo; [[ $W == 10_* ]] && X=${X}_tc
python3 $S/fb/shift.py $R /tmp/shift > $o/shift.log 2>&1
P=""; T() { $2 --ros-args -r __node:=tracker_node --params-file $S/sins_occ/cfg/$3/tracker.yaml -p use_sim_time:=true -p "camera_names:=$C" -p yolo2d_topic_template:=/yolo_seg_track/{camera}/detections -p track_debug_csv:=$o/$1.csv -r /sins/tracker/tracks:=/$1/tracks -r /sins/tracker/tracks_markers:=/$1/markers -r /perception/tracked_dynamic_obstacles:=/$1/obstacles > $o/$1.log 2>&1 & P="$P $!"; }
T old $S/occ/tracker_090a6f0 coda_v14bh; T off $S/occ/b/tracker_node coda_v14bh; T off2 $S/occ/b/tracker_node coda_v14bh; T old2 $S/occ/tracker_090a6f0 coda_v14bh; T on $S/occ/b/tracker_node coda_v15fb
$S/occ/b/preprocessing_node --ros-args --params-file $S/sins_occ/cfg/coda_v15fb/preprocessing.yaml -p use_sim_time:=true -p calibration_enabled:=false -p "camera_names:=$C" > $o/pp.log 2>&1 & P="$P $!"
sleep 2; setsid ros2 bag record --use-sim-time -o $o/bag -s mcap /old/obstacles /old2/obstacles /off2/obstacles /off/obstacles /on/obstacles > $o/rec 2>&1 & r=$!; sleep 3
timeout -k 3 110 ros2 bag play -i /tmp/shift $B -i $X --clock --topics /velodyne_points /sins/dbscan_detector/fused/detections3d /sins/dbscan_detector/fused/points_thin /tf /tf_static /odometry/filtered /yolo_seg_track/front_camera/detections /yolo_seg_track/stereo_camera/detections /front_camera/camera/color/camera_info /stereo_camera/camera/color/camera_info > $o/play 2>&1
sleep 1; kill -TERM $r; for i in $(seq 20); do [ -e $o/bag/metadata.yaml ] && break; sleep 0.5; done; kill -INT $P; sleep 1; chown -R 1000:1000 $S/fb/$OUT
