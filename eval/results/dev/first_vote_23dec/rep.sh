# in container: rep.sh <run bag> <window> <out> <cams> <extra tracker args...>
S=/tmp/claude-1000/s/993982150894/scratchpad; R=$1; W=$2; o=$S/fv/o/$3; C=$4; shift 4
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; rm -rf $o; mkdir -p $(dirname $o)
D=$HOME_DS/derived/coda_windows; [ -d $D/coda$W ] && B="-i $D/coda$W"; X=$D/coda${W}_stereo; [[ $W == 10_* ]] && X=${X}_tc
$S/fv/b/tracker_node --ros-args --params-file $S/fv/src/cfg/coda_v11vl/tracker.yaml -p use_sim_time:=true -p "camera_names:=$C" "$@" > $o.log 2>&1 & T=$!
sleep 2; setsid ros2 bag record --use-sim-time -o $o -s mcap /perception/tracked_dynamic_obstacles /sins/tracker/tracks > $o.rec 2>&1 & P=$!; sleep 3
timeout -k 3 100 ros2 bag play -i $R $B -i $X --clock --topics /sins/dbscan_detector/fused/detections3d /tf /tf_static /odometry/filtered /yolo_seg_track/front_camera/detections /yolo_seg_track/stereo_camera/detections /front_camera/camera/color/camera_info /stereo_camera/camera/color/camera_info > $o.play 2>&1
sleep 1; kill -TERM $P; for i in $(seq 20); do [ -e $o/metadata.yaml ] && break; sleep 0.5; done; kill -INT $T; sleep 1; chown -R 1000:1000 $S/fv/o
