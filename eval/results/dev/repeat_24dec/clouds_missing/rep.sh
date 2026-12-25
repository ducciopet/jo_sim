# rep.sh <run bag> <window> <tag>
S=/tmp/claude-1000/s/993982150894/scratchpad; R=$1; W=$2; G=$3; o=/tmp/o; mkdir -p $o
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST CYCLONEDDS_URI=file://$S/occ/cdds.xml RMW_IMPLEMENTATION=rmw_cyclonedds_cpp TLOG=$S/up/o/${W}_$G.txt
A="-p use_sim_time:=true -p calibration_enabled:=false -p camera_names:=[stereo_camera]"; C=$S/sins_occ/cfg/coda_v14bh; X=stereo_camera
${PPB:-$S/up/b/pp} --ros-args --params-file $C/preprocessing.yaml $A $PPX > $o/pp.log 2>&1 & P=$!
${SSB:-$S/seed/b/ss_old} --ros-args --params-file $C/static_structures.yaml $A $SSX -p $X.is_native_depth_frame:=true -p $X.depth_to_color_extrinsics_topic:=/$X/camera/extrinsics/depth_to_color > $o/ss.log 2>&1 & P="$P $!"
python3 /rp/stereo_depth_node.py --ros-args -p use_sim_time:=true -p camera:=$X > $o/st.log 2>&1 & P="$P $!"
python3 /rp/realsense_bag_adapter.py --ros-args -p cloud_stride:=${STRIDE:-1} -p use_sim_time:=true -p "camera_names:=[$X]" > $o/ad.log 2>&1 & P="$P $!"
sleep 5; D=$HOME_DS/derived/coda_windows; timeout -k 3 100 ros2 bag play -i $D/coda$W -i $R -i $D/coda${W}_stereo --clock --topics /velodyne_points /tf /tf_static /odometry/filtered /$X/camera/color/camera_info /$X/camera/color/image_raw /$X/right/image_raw /$X/right/camera_info > $o/play 2>&1
sleep 1; for q in $P; do echo "cpu $(tr "\0" " " < /proc/$q/cmdline | cut -c1-60) $(cut -d" " -f14,15 /proc/$q/stat)"; done > ${TLOG%.txt}.cpu; kill -INT $P; sleep 1; chown 1000:1000 $TLOG ${TLOG%.txt}.cpu
