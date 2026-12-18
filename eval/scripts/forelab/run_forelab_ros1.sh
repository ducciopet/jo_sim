#!/bin/bash
# ForeLab (15/12/2026) runs of the ROS1 baselines on the LOQ (18/12/2026). Same containers, parameter files and protocol
# as the May-lab runs (eval/baselines/<m>/run_<m>.sh: detector started 12 s before the bag, playback at 1x, shared
# odometry), with only the ForeLab inputs:
#  - input bag = reduced robot bag (bags/forelab_loq/forelab_<seq>) + mocap odometry (odom_forelab_<seq>), ROS2 -> ROS1
#    with rosbags-convert, the May-lab topic list of each method; the colour and depth streams are COMPRESSED in ForeLab,
#    so LV-DOT / Xu get the compressed topics and eval/baselines/forelab_decode_ros1.py decodes them in the container
#    to the raw topics the May runs read (input adapter, as SINS's ROS2 `republish`);
#  - sensor values of the ForeLab bag (*_forelab.yaml / *_forelab.launch: camera_info intrinsics, URDF velodyne z 0.652).
# usage: run_forelab_ros1.sh <dynablox|mdetector|lvdot|xu> <moving|steady> <tag F|F2|F3>
set -e
M=$1; SEQ=$2; TAG=$3
R=/home/duccio/Desktop/jo_sim_sins; B=$R/bags; E=$R/eval/baselines; FL=$B/forelab_loq
SRC=$FL/forelab_$SEQ; ODOM=$FL/odom_forelab_$SEQ
IN=$FL/ros1_in/${M}_$SEQ.bag; OUT=${M}${TAG}_forelab_$SEQ; OD=$FL/ros1_out; mkdir -p $FL/ros1_in $OD
CI=/front_camera/camera/color/image_raw/compressed; DI=/front_camera/camera/depth/image_rect_raw/compressedDepth
if [ ! -e $IN ]; then
  case $M in
    dynablox) rosbags-convert --src $SRC $ODOM --dst $IN.raw.bag --dst-typestore ros1_noetic --include-topic /velodyne_points /odometry/filtered /tf
              # scans re-timed to the May-lab arrival latency (Dynablox does not wait for TF; see forelab_shift_clouds.py)
              python3 $E/forelab_shift_clouds.py $IN.raw.bag $IN ${DYNABLOX_LAT_MS:?} && rm -f $IN.raw.bag ;;
    mdetector) FORELAB_SRC=$SRC FORELAB_ODOM=$ODOM BASE_TO_VELODYNE="0.03 0.029 0.652" python3 $E/mdetector/make_input.py forelab_$SEQ $IN ;;
    lvdot) rosbags-convert --src $SRC $ODOM --dst $IN --dst-typestore ros1_noetic --include-topic /velodyne_points $DI $CI /odometry/filtered ;;
    xu) rosbags-convert --src $SRC $ODOM --dst $IN --dst-typestore ros1_noetic --include-topic $DI /odometry/filtered ;;
  esac
fi
rm -f $OD/$OUT.bag $OD/$OUT.bag.active; LG=$OD/${OUT}_logs; mkdir -p $LG
case $M in
  dynablox) IMG=dynablox-noetic:upstream; WS=/ws; LAUNCH=/jo/run_dynablox_jo_forelab.launch; D=$E/dynablox; GPU=""
            TOP="/motion_detector/visualization/clusters /odometry/filtered" ;;
  mdetector) IMG=mdetector-noetic:upstream; WS=/ws; LAUNCH=/jo/run_mdetector_jo.launch; D=$E/mdetector; GPU=""
            TOP="/m_detector/point_out /m_detector/frame_out /odom_velodyne" ;;
  lvdot) IMG=lvdot-noetic:upstream; WS=/catkin_ws; LAUNCH=/jo/run_detector_jo_forelab.launch; D=$E/lvdot; GPU="--gpus all"
            TOP="/onboard_detector/dynamic_bboxes /onboard_detector/tracked_bboxes /odometry/filtered" ;;
  xu) IMG=xu-rgbd-noetic:upstream; WS=/catkin_ws; LAUNCH=/jo/run_detector_jo_forelab.launch; D=$E/xu_rgbd; GPU=""
            TOP="/onboard_detector/dynamic_bboxes /onboard_detector/tracked_bboxes /odometry/filtered" ;;
esac
# FORELAB_CALIB=1: *_forelab_calib.launch/yaml = corrected extrinsics (calib_18dec.md, extrinsics_forelab.json)
[ "${FORELAB_CALIB:-0}" = 1 ] && case $M in lvdot|xu) LAUNCH=${LAUNCH%.launch}_calib.launch ;; esac
DEC=""; case $M in lvdot|xu) DEC="python3 /dec/forelab_decode_ros1.py > /out/${OUT}_logs/decode.log 2>&1 &" ;; esac
docker run --rm $GPU --name ${M}_forelab_run -v $FL:/fl -v $OD:/out -v $D:/jo -v $E:/dec $IMG bash -c "
  source /opt/ros/noetic/setup.bash && source $WS/devel/setup.bash
  roscore > /out/${OUT}_logs/roscore.log 2>&1 &
  sleep 4; rosparam set use_sim_time true
  $DEC
  roslaunch $LAUNCH > /out/${OUT}_logs/detector.log 2>&1 &
  sleep 12
  rosbag record -O /out/$OUT.bag $TOP __name:=rec > /out/${OUT}_logs/rec.log 2>&1 &
  sleep 2
  rosbag play --clock -q /fl/ros1_in/${M}_$SEQ.bag > /out/${OUT}_logs/play.log 2>&1
  sleep 3; rosnode kill /rec; sleep 2
  cp ~/.ros/log/latest/*.log /out/${OUT}_logs/ 2>/dev/null || true
"
echo "done $OUT"
