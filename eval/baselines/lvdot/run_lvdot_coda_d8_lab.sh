#!/bin/bash
# LAB PC copy of run_lvdot_coda_d8.sh (11/12, paths only: B, python venv, CODa root, safe_rm_lab; + YOLO 2D output /yolo_detector/detected_bounding_boxes recorded, laptop request after the pilot). D8 (LV-DOT CODa rerun, faithful input), ONE run: upstream LV-DOT (lvdot-noetic:upstream, same container as before) on one CODa window, detector started 12 s before the bag, 1x.
# Same as run_lvdot_coda.sh (ZED windows 11/12) / run_lvdot_coda_stereo.sh (stereo-only windows 2/3/18, stereo-SGBM depth, LVDOT_OUT_SCALE 0.46875 as in coda_v2) with TWO sensor-interface
# changes and nothing else: (a) pose.pose.position.z of /odometry/filtered set to 0 in the input bag (zero_odom_z.py; crop 0.2..2.0 m relative to the ground), (b) color_image_topic of the
# parameter file set to the bag's /front_camera/camera/color/image_raw (the file had upstream's /camera/color/image_raw, which the bag does not carry).
# usage: run_lvdot_coda_d8.sh <window e.g. coda2_w3> <out name e.g. lvdotF1_coda2_w3>
set -e
W=$1; OUT=$2
D=$(cd $(dirname $0) && pwd); R=$(cd $D/../../.. && pwd); B=/home/punk-opc/Desktop/jo_sim_sins/bags/final_scratch/lvdot_d8; IN=$B/lvdot_tmp/in_$W.bag; RAW=$B/lvdot_tmp/raw_$W.bag
. $D/../safe_rm_lab.sh
export PATH=$HOME/.venvs/lvdot_d8/bin:$PATH
CODA=${CODA:-/mnt/nas-imperatore/datasets_SINS/CODa}
mkdir -p $B/lvdot_tmp $B/lvdot_out
case $W in coda11_*|coda12_*) MODE=zed; PM=$D/make_param_coda.py ;; *) MODE=stereo; PM=$D/make_param_coda_stereo.py; export LVDOT_OUT_SCALE=0.46875 ;; esac
if [ ! -e $IN ]; then
  if [ $MODE = zed ]; then
    safe_rm $RAW; rosbags-convert --src $B/coda/$W $B/coda/${W}_odom --dst $RAW --dst-typestore ros1_noetic \
      --include-topic /velodyne_points /front_camera/camera/depth/image_rect_raw /front_camera/camera/color/image_raw /odometry/filtered
  else
    safe_rm $RAW; python3 $D/make_input_lvdot_stereo.py $B/coda/$W $RAW
  fi
  python3 $D/zero_odom_z.py $RAW $IN.tmp && mv $IN.tmp $IN; safe_rm $RAW
fi
python3 $PM $B/coda/$W $CODA $B/lvdot_tmp/param_$W.yaml
sed -i 's|^color_image_topic: /camera/color/image_raw|color_image_topic: /front_camera/camera/color/image_raw|' $B/lvdot_tmp/param_$W.yaml
grep -q '^color_image_topic: /front_camera/camera/color/image_raw' $B/lvdot_tmp/param_$W.yaml || { echo "color topic not set"; exit 1; }
sed "s|/jo/detector_param_jo.yaml|/bags/lvdot_tmp/param_$W.yaml|" $D/run_detector_jo.launch > $B/lvdot_tmp/launch_$W.launch
safe_rm $B/lvdot_out/$OUT.bag $B/lvdot_out/$OUT.bag.active; mkdir -p $B/lvdot_out/${OUT}_logs
docker run --rm --gpus all --name lvdot_run -v $B:/bags -v $D:/jo lvdot-noetic:upstream bash -c "
  source /opt/ros/noetic/setup.bash && source /catkin_ws/devel/setup.bash
  roscore > /bags/lvdot_out/${OUT}_logs/roscore.log 2>&1 &
  sleep 4; rosparam set use_sim_time true
  roslaunch /bags/lvdot_tmp/launch_$W.launch > /bags/lvdot_out/${OUT}_logs/detector.log 2>&1 &
  sleep 12
  rosbag record -O /bags/lvdot_out/$OUT.bag /onboard_detector/dynamic_bboxes /onboard_detector/tracked_bboxes /odometry/filtered /yolo_detector/detected_bounding_boxes __name:=rec > /bags/lvdot_out/${OUT}_logs/rec.log 2>&1 &
  sleep 2
  rosbag play --clock -q /bags/lvdot_tmp/in_$W.bag > /bags/lvdot_out/${OUT}_logs/play.log 2>&1
  sleep 2; rosnode kill /rec; sleep 2
"
touch $B/lvdot_out/$OUT.done
echo "done $OUT"
