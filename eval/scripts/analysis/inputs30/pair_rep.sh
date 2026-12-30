S=${SINS_SCRATCH:?work folder}; W=$1; export ROS_DOMAIN_ID=$2; o=$S/pair/$W; F=$S/sins_occ/cfg/coda_v22cr; R=/home/ros/bags/replay
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml; mkdir -p $o
D=$HOME_DS/derived/scan80_root/derived/coda_windows; [[ $W == 10_* || $W == 0_* ]] && D=$HOME_DS/derived/frontcal_root/derived/coda_windows; X=$D/coda${W}_stereo; [[ $W == 10_* ]] && X=${X}_tc
python3 $R/realsense_bag_adapter.py --ros-args -p use_sim_time:=true -p "camera_names:=[stereo_camera]" -p publish_cloud:=false > $o/adapter.log 2>&1 &
python3 $R/stereo_depth_node.py --ros-args -p use_sim_time:=true -p camera:=stereo_camera -p info_first:=true > $o/stereo.log 2>&1 &
sed 's/^yolo_seg_track_detector:/"\/**":/' $F/detection.yaml > /tmp/det.yaml
ros2 run sins yolo_seg_track_node.py --ros-args --params-file /tmp/det.yaml -p use_sim_time:=true -p "camera_names:=[stereo_camera]" > $o/yolo.log 2>&1 &
P=""; T() { $2 --ros-args -r __node:=preprocessing_node --params-file $F/preprocessing.yaml -p use_sim_time:=true -p calibration_enabled:=false -p yolo_leaf_method:=mask -p depth_transport:=raw -p "camera_names:=[stereo_camera]" -p stereo_camera.yolo_mask_topic:=/yolo_seg_track/stereo_camera/instance_masks -p stereo_camera.yolo_detections_topic:=/yolo_seg_track/stereo_camera/detections $3 -r /sins/stereo_camera/semantic_leaves:=/$1/leaves -r /sins/lidar/processed:=/$1/lidar > $o/$1.log 2>&1 & P="$P $!"; }
cd /home/ros/src/sins
T old $S/occ/pp_before30; T old2 $S/occ/pp_before30; T off $S/occ/b/preprocessing_node; T on $S/occ/b/preprocessing_node "-p yolo_leaf_sync_image_offset:=true"
sleep 14; setsid ros2 bag record --use-sim-time -o $o/bag -s mcap /old/leaves /old2/leaves /off/leaves /on/leaves /yolo_seg_track/stereo_camera/detections /sins/stereo_camera/image_time_offset > $o/rec 2>&1 & r=$!; sleep 17
timeout -k 3 100 ros2 bag play --delay 2 -i $D/coda$W -i $D/coda${W}_odom -i $X --clock > $o/play 2>&1; sleep 2; kill -TERM $r; for i in $(seq 30); do [ -e $o/bag/metadata.yaml ] && break; sleep 0.5; done; kill -INT $P; sleep 1; chown -R 1000:1000 $o
