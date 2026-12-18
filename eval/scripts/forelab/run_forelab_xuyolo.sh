#!/bin/bash
# ForeLab Xu et al. WITH YOLO: run_xu_rgbd_yolo.sh protocol (detector + YOLO node, 12 s head start, play 1x, same recorded
# topics, no GPU as in May) with run_detector_jo_yolo_forelab.launch. Input = the compressed streams + odometry
# (rosbags-convert); make_input_yolo.py's treatment (resize to 848x480, aligned depth) is applied online by
# eval/baselines/forelab_decode_yolo_ros1.py in the container (a precomputed raw bag would be ~27 GB per sequence).
# One sequence at a time: build, F/F2/F3, delete input. Needs image xu-rgbd-noetic:upstream loaded.
# usage: run_forelab_xuyolo.sh <moving|steady>
set -e
XL=run_detector_jo_yolo_forelab.launch; [ "${FORELAB_CALIB:-0}" = 1 ] && XL=run_detector_jo_yolo_forelab_calib.launch   # corrected extrinsics
SEQ=$1; R=/home/duccio/Desktop/jo_sim_sins; FL=$R/bags/forelab_loq; X=$R/eval/baselines/xu_rgbd
IN=$FL/ros1_in/xuyolo_$SEQ.bag; OD=$FL/ros1_out; mkdir -p $FL/ros1_in $OD
log() { echo "$(date '+%F %T') $* | df $(df -h --output=avail / | tail -1 | tr -d ' ')"; }
CI=/front_camera/camera/color/image_raw/compressed; DI=/front_camera/camera/depth/image_rect_raw/compressedDepth
[ -e $IN ] || { log "build $IN"; rosbags-convert --src $FL/forelab_$SEQ $FL/odom_forelab_$SEQ --dst $IN.tmp.bag --dst-typestore ros1_noetic --include-topic $DI $CI /odometry/filtered && mv $IN.tmp.bag $IN; ls -la $IN; }
for TAG in F F2 F3; do
  OUT=xuyolo${TAG}_forelab_$SEQ; LG=$OD/${OUT}_logs; rm -f $OD/$OUT.bag $OD/$OUT.bag.active; mkdir -p $LG
  log "start $OUT"
  docker run --rm --name xuyolo_forelab_run -v $FL:/fl -v $OD:/out -v $X:/jo -v $R/eval/baselines:/dec xu-rgbd-noetic:upstream bash -c "
    source /opt/ros/noetic/setup.bash && source /catkin_ws/devel/setup.bash
    roscore > /out/${OUT}_logs/roscore.log 2>&1 &
    sleep 4; rosparam set use_sim_time true
    ln -sf /usr/bin/python3 /usr/bin/python
    python3 /dec/forelab_decode_yolo_ros1.py > /out/${OUT}_logs/decode.log 2>&1 &
    roslaunch /jo/$XL > /out/${OUT}_logs/detector.log 2>&1 &
    sleep 12
    rosbag record -O /out/$OUT.bag /onboard_detector/dynamic_bboxes /onboard_detector/tracked_bboxes /yolo_detector/detected_bounding_boxes /odometry/filtered __name:=rec > /out/${OUT}_logs/rec.log 2>&1 &
    sleep 2
    rosbag play --clock -q /fl/ros1_in/xuyolo_$SEQ.bag > /out/${OUT}_logs/play.log 2>&1
    sleep 3; rosnode kill /rec; sleep 2
    cp ~/.ros/log/latest/*.log /out/${OUT}_logs/ 2>/dev/null || true
  " && rc=0 || rc=$?
  log "end $OUT rc=$rc size=$(stat -c %s $OD/$OUT.bag 2>/dev/null)"
done
rm -f -- "${IN:?}"; log "removed input $SEQ"
