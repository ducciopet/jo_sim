# in container: rep.sh <run bag> <window> <cams> <out>
S=/tmp/claude-1000/s/993982150894/scratchpad; R=$1; W=$2; C=$3; o=$4/$W
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$S/occ/cdds.xml; rm -rf $o; mkdir -p $o
D=$HOME_DS/derived/coda_windows; X=$D/coda${W}_stereo; [[ $W == 10_* ]] && X=${X}_tc
python3 $S/mv/replay_points.py $R $D/coda$W $D/coda${W}_gt.json /tmp/in > $o/points.log 2>&1 || exit 1
P=""; A=""; T() { n=$1; shift; $S/occ/b/tracker_node --ros-args -r __node:=tracker_node --params-file $S/sins_occ/cfg/coda_v19pb/tracker.yaml -p use_sim_time:=true -p "camera_names:=$C" -p yolo2d_topic_template:=/yolo_seg_track/{camera}/detections -p track_debug_csv:=$o/$n.csv "$@" -r /sins/tracker/tracks:=/$n/tracks -r /sins/tracker/tracks_markers:=/$n/markers -r /perception/tracked_dynamic_obstacles:=/$n/obstacles > $o/$n.log 2>&1 & P="$P $!"; A="$A /$n/obstacles"; }
source $S/mv/arms.sh
$S/occ/b/preprocessing_node --ros-args --params-file $S/sins_occ/cfg/coda_v19pb/preprocessing.yaml -p use_sim_time:=true -p calibration_enabled:=false -p "camera_names:=$C" > $o/pp.log 2>&1 & P="$P $!"
sleep 2; setsid ros2 bag record --use-sim-time -o $o/bag -s mcap $A > $o/rec 2>&1 & r=$!; sleep 3
timeout -k 3 110 ros2 bag play -i /tmp/in -i $D/coda$W -i $X --clock 1000 --topics /velodyne_points /sins/dbscan_detector/fused/detections3d /sins/dbscan_detector/fused/points_by_box /tf /tf_static /odometry/filtered /yolo_seg_track/front_camera/detections /yolo_seg_track/stereo_camera/detections /front_camera/camera/color/camera_info /stereo_camera/camera/color/camera_info > $o/play 2>&1
sleep 1; kill -TERM $r; for i in $(seq 20); do [ -e $o/bag/metadata.yaml ] && break; sleep 0.5; done; kill -INT $P; sleep 1; chown -R 1000:1000 $4
