#!/bin/bash
# LV-DOT upstream sanity run on its own demo bag (corridor_demo.bag, no labels; user 2/12, after FOVEXIT).
# Upstream config and launch untouched (rviz removed). Records LV-DOT outputs for a qualitative + rate/latency check.
set -e
D=${DEMO_DIR:-/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext/lvdot_demo}; OUTN=${OUTN:-lvdot_demo_out}; L=$D/logs_$OUTN; mkdir -p $L
docker run --rm --gpus all --name lvdot_demo -v $D:/demo -v $(cd $(dirname $0) && pwd):/jo lvdot-noetic:upstream bash -c "
  source /opt/ros/noetic/setup.bash && source /catkin_ws/devel/setup.bash
  rosbag info /demo/corridor_demo.bag > /demo/logs_$OUTN/bag_info.txt 2>&1
  roscore > /demo/logs_$OUTN/roscore.log 2>&1 &
  sleep 4; rosparam set use_sim_time true
  roslaunch /jo/run_detector_upstream_headless.launch > /demo/logs_$OUTN/detector.log 2>&1 &
  sleep 12
  rosbag record -O /demo/$OUTN.bag /onboard_detector/dynamic_bboxes /onboard_detector/tracked_bboxes /onboard_detector/filtered_bboxes /onboard_detector/lidar_bboxes /onboard_detector/visual_bboxes __name:=rec > /demo/logs_$OUTN/rec.log 2>&1 &
  sleep 2
  rosbag play --clock -q /demo/corridor_demo.bag > /demo/logs_$OUTN/play.log 2>&1
  sleep 2; rosnode kill /rec; sleep 2
  cp ~/.ros/log/latest/yolov11_detector_node*.log /demo/logs_$OUTN/ 2>/dev/null || true
"
echo "done lvdot demo"
