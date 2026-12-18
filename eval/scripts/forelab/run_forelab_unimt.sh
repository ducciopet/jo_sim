#!/bin/bash
# ForeLab UniMT (CMDT) + SimpleTrack: run_unimt.sh protocol unchanged (GPU, model load then 12 s, record /unimt/tracks,
# /unimt/detections, play 1x) with infer_jo_forelab.py (ForeLab K and LiDAR z only) and the ForeLab inputs: velodyne +
# compressed color + mocap odometry; the color is decoded in the container by forelab_decode_ros1.py (as for LV-DOT/Xu).
# usage: run_forelab_unimt.sh <moving|steady> <rep a|b|c>
set -e
SEQ=$1; REP=$2; R=/home/duccio/Desktop/jo_sim_sins; FL=$R/bags/forelab_loq; U=$R/eval/baselines/unimt
IN=$FL/ros1_in/unimt_$SEQ.bag; OD=$FL/ros1_out; OUT=unimt${REP}_forelab_$SEQ; mkdir -p $FL/ros1_in $OD
CI=/front_camera/camera/color/image_raw/compressed
[ -e $IN ] || { rosbags-convert --src $FL/forelab_$SEQ $FL/odom_forelab_$SEQ --dst $IN.tmp.bag --dst-typestore ros1_noetic --include-topic /velodyne_points $CI /odometry/filtered && mv $IN.tmp.bag $IN; }
rm -f $OD/$OUT.bag $OD/$OUT.bag.active; mkdir -p $OD/${OUT}_logs
docker run --rm --gpus all --name unimt_forelab_run -v $FL:/fl -v $OD:/out -v $U:/jo -v $R/eval/baselines:/dec \
  -v $U/ckpts/wheelchair.pth:/ws/src/detection/ckpts/cmdt_wheelchair.pth:ro unimt-noetic:upstream bash -c "
  source /opt/ros/noetic/setup.bash; export PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages
  roscore > /out/${OUT}_logs/roscore.log 2>&1 &
  sleep 4; rosparam set use_sim_time true
  /usr/bin/python3 /dec/forelab_decode_ros1.py > /out/${OUT}_logs/decode.log 2>&1 &
  cd /ws && python3.10 -u /jo/infer_jo_forelab.py > /out/${OUT}_logs/detector.log 2>&1 &
  for i in \$(seq 300); do grep -q 'finish init' /out/${OUT}_logs/detector.log && break; sleep 1; done; sleep 12
  rosbag record -O /out/$OUT.bag /unimt/tracks /unimt/detections /odometry/filtered __name:=rec > /out/${OUT}_logs/rec.log 2>&1 &
  sleep 2
  rosbag play --clock -q /fl/ros1_in/unimt_$SEQ.bag > /out/${OUT}_logs/play.log 2>&1
  sleep 2; rosnode kill /rec; sleep 2
"
echo "done $OUT size=$(stat -c %s $OD/$OUT.bag)"
