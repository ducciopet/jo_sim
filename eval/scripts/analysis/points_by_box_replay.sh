#!/bin/bash
# track_points_by_box (sins v10-vehbox, 27/12): old and new tracker side by side on the recorded messages of one run. in the SINS container:
# points_by_box_replay.sh <recorded bag> <out dir> <cyclonedds xml> <ROS domain> [boxes delayed, s: the full cloud is then always there first, for a comparison of the tracks]; arms: off, off2 = coda_v17sp (fused/clusters), on = coda_v19pb (fused/points_by_box)
R=$1; o=$2; source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST CYCLONEDDS_URI=file://$3 ROS_DOMAIN_ID=$4; rm -rf $o; mkdir -p $o
P=""; C=$(ros2 pkg prefix sins)/share/sins/cfg
for a in off:coda_v17sp off2:coda_v17sp on:coda_v19pb; do n=${a%%:*}
  $(ros2 pkg prefix sins)/lib/sins/tracker_node --ros-args -r __node:=tracker_node --params-file $C/${a##*:}/tracker.yaml -p use_sim_time:=true -p "camera_names:=[front_camera, stereo_camera]" -p yolo2d_topic_template:=/yolo_seg_track/{camera}/detections \
    -r /sins/tracker/tracks:=/$n/tracks -r /sins/tracker/tracks_markers:=/$n/markers -r /perception/tracked_dynamic_obstacles:=/$n/obstacles > $o/$n.log 2>&1 & P="$P $!"; done
M=""; if [ -n "$5" ]; then M="--remap /sins/dbscan_detector/fused/detections3d:=/boxes"
  python3 -c "
import rclpy,sys,time,threading,queue
from vision_msgs.msg import Detection3DArray as D
rclpy.init(); n=rclpy.create_node('relay'); p=n.create_publisher(D,'/sins/dbscan_detector/fused/detections3d',10); q=queue.Queue()
def w():
    while True:
        t,m=q.get(); time.sleep(max(0,t+$5-time.time())); p.publish(m)
threading.Thread(target=w,daemon=True).start(); n.create_subscription(D,'/boxes',lambda m:q.put((time.time(),m)),10); rclpy.spin(n)" > $o/relay.log 2>&1 & P="$P $!"; fi
sleep 2; ros2 bag record --use-sim-time -o $o/bag -s mcap /off/obstacles /off2/obstacles /on/obstacles /off/tracks /off2/tracks /on/tracks > $o/rec 2>&1 & r=$!; sleep 3
timeout -k 3 80 ros2 bag play -i $R --clock --exclude-topics /sins/tracker/tracks /perception/tracked_dynamic_obstacles $([ -n "$M" ] && echo $M) > $o/play 2>&1
sleep 1; kill -INT $P; kill -TERM $r; for i in $(seq 20); do [ -e $o/bag/metadata.yaml ] && break; sleep 0.5; done
