S=<scratch>; W=$1; o=$S/stage/$W; F=$S/sins_occ/cfg/coda_v22cr
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST CYCLONEDDS_URI=file://$S/occ/cdds.xml HOME=/tmp; rm -rf $o; mkdir -p $o; D=$HOME_DS/derived/scan80_root/derived/coda_windows; P=""
$S/occ/b/preprocessing_node --ros-args --params-file $F/preprocessing.yaml -p use_sim_time:=true -p calibration_enabled:=false -p "camera_names:=[stereo_camera]" > $o/pp.log 2>&1 & P="$P $!"
$S/occ/b/static_structures_node --ros-args --params-file $F/static_structures.yaml -p use_sim_time:=true -p "camera_names:=[stereo_camera]" > $o/ss.log 2>&1 & P="$P $!"
$S/occ/b/dbscan_detector_node --ros-args --params-file $F/dbscan_detector.yaml -p use_sim_time:=true -p "camera_names:=[stereo_camera]" > $o/db.log 2>&1 & P="$P $!"
sleep 3; setsid ros2 bag record --use-sim-time -o $o/bag -s mcap /sins/lidar/above_ground /sins/lidar/processed /sins/static_structures/wall_markers /sins/dbscan_detector/lidar/detections3d /tf /tf_static /odometry/filtered > $o/rec 2>&1 & r=$!; sleep 3
timeout -k 3 150 ros2 bag play -i $D/coda$W -i $D/coda${W}_odom --clock --topics /velodyne_points /tf /tf_static /odometry/filtered > $o/play 2>&1; sleep 1; kill -TERM $r; for i in $(seq 30); do [ -e $o/bag/metadata.yaml ] && break; sleep 0.5; done; kill -INT $P; sleep 1; chown -R 1000:1000 $o
