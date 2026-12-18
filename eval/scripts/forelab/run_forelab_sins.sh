#!/bin/bash
# ForeLab (15/12/2026) SINS run, inside the jo_sim_sins container (LOQ, 18/12/2026). Same harness as the May-lab finals
# (run_final.sh 'lab': run_method.sh v2, ADAPTER=1, camera_names:=front_camera raw_depth_transport:=raw, profile
# lab_ucar1lccbma_v2 of paper-v2 220a266, EXTRA_TOPICS as the finals). ForeLab difference: the robot bag holds the depth
# only as compressedDepth, so image_transport republishes it to raw /front_camera/camera/depth/image_rect_raw, from which
# the adapter builds /front_camera/camera/depth/color/points exactly as for the May bags (raw depth). Colour is natively
# compressed (what YOLO reads). Odometry = prepared/odom_forelab_<seq> (mocap pose of Jo), played with the bag.
# usage (container): bash run_forelab_sins.sh <moving|steady> <tag e.g. S2>
SEQ=$1; TAG=$2; B=/home/ros/bags/forelab_loq; OUT=$B/runs/${TAG}_forelab_$SEQ
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
mkdir -p $B/runs; [ -e $OUT ] && { echo "exists $OUT"; exit 1; }
ros2 run image_transport republish --ros-args -p in_transport:=compressedDepth -p out_transport:=raw -p use_sim_time:=true \
  -r in/compressedDepth:=/front_camera/camera/depth/image_rect_raw/compressedDepth -r out:=/front_camera/camera/depth/image_rect_raw \
  > $B/runs/${TAG}_forelab_${SEQ}_republish.log 2>&1 &
RP=$!
EXTRA_TOPICS='/sins/tracker/tracks /sins/dbscan_detector/fused/detections3d /yolo_seg_track/front_camera/detections /tf /tf_static' \
ADAPTER=1 V2_ARGS="env:=${PROF:-lab_ucar1lccbma_v2} camera_names:=front_camera raw_depth_transport:=raw" \
  bash /home/ros/bags/replay/run_method.sh v2 $B/forelab_$SEQ $B/odom_forelab_$SEQ $OUT
kill $RP 2>/dev/null
