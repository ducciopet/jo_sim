S=/tmp/claude-1000/s/993982150894/scratchpad; R=$1; W=$2; V=$3; DL=$4; o=/tmp/o; mkdir -p $o
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST CYCLONEDDS_URI=file://$S/occ/cdds.xml
A="-p use_sim_time:=true -p calibration_enabled:=false -p camera_names:=[stereo_camera]"; C=$S/sins_occ/cfg/coda_v14bh; X=stereo_camera
$S/occ/pp_f3a5f1f --ros-args --params-file $C/preprocessing.yaml $A > $o/pp.log 2>&1 & P=$!
$S/seed/b/ss_$V --ros-args --params-file $C/static_structures.yaml $A -p $X.is_native_depth_frame:=true -p $X.depth_to_color_extrinsics_topic:=/$X/camera/extrinsics/depth_to_color > $o/ss.log 2>&1 & P="$P $!"
python3 /rp/stereo_depth_node.py --ros-args -p use_sim_time:=true -p camera:=$X > $o/st.log 2>&1 & P="$P $!"
sleep $DL; python3 /rp/realsense_bag_adapter.py --ros-args -p use_sim_time:=true -p "camera_names:=[$X]" > $o/ad.log 2>&1 & P="$P $!"
python3 $S/seed/hash.py > $S/seed/o2/${W}_${V}_$DL.txt 2> $o/h & P="$P $!"
sleep 5; D=$HOME_DS/derived/coda_windows; timeout -k 3 100 ros2 bag play -i $D/coda$W -i $R -i $D/coda${W}_stereo --clock --topics /velodyne_points /tf /tf_static /odometry/filtered /$X/camera/color/camera_info /$X/camera/color/image_raw /$X/right/image_raw /$X/right/camera_info > $o/play 2>&1
sleep 1; kill -INT $P; sleep 1; grep -E "floor|extrinsics|ached|WARN" $o/ss.log | tail -4 | cut -c1-200; tail -2 $o/st.log | cut -c1-200; grep -c . $o/pp.log
