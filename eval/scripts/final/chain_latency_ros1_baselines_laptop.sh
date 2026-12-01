#!/bin/bash
# Baseline latency on the laptop, part 3 (1/12): the ROS1 baselines, end to end like SINS (rec - stamp, sim clock, 1x).
# Dynablox and M-detector on CODa 2/3/18 (9 windows, the accuracy runners at RATE 1), LV-DOT on the lab (6 seqs; it needs
# an RGB-D camera, which CODa 2/3/18 lack). Same foreign-load gate. Outputs <method>_out/LAT_* (new names only).
cd $(dirname $0)/../../..
B=$PWD/bags; R=eval/results/latency_laptop/baselines; mkdir -p $R
FL="python3 eval/scripts/final/foreign_load.py --dt 5"
gate() { local ok=0 t0=$(date +%s); while [ $ok -lt 4 ]; do read c g <<< "$($FL)"
  if [ "${c:-999}" -lt 150 ] && [ "${g:-999}" -lt 30 ]; then ok=$((ok+1)); else ok=0; fi
  [ $(( $(date +%s) - t0 )) -ge 3600 ] && { echo loaded; return; }; [ $ok -lt 4 ] && sleep 25; done; echo quiet; }
nscans() { python3 -c "import yaml;i=yaml.safe_load(open('$1/metadata.yaml'))['rosbag2_bagfile_information'];print([t['message_count'] for t in i['topics_with_message_count'] if t['topic_metadata']['name']=='$2'][0])" 2>/dev/null; }
L=$R/ros1_latency.jsonl
for w in 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3; do
  n=$(nscans $B/coda/coda$w /velodyne_points)
  O=LAT_dynablox_coda$w; if [ ! -e $B/dynablox_out/$O.done ]; then G=$(gate); TMPD=latency_tmp RUN_TIMEOUT=900 bash eval/baselines/dynablox/run_dynablox_coda.sh coda$w $O > /dev/null 2>&1
    echo "{\"method\":\"dynablox\",\"item\":\"coda$w\",\"gate\":\"$G\",\"lat\":$(python3 eval/scripts/analysis/ros1_latency.py $B/dynablox_out/$O.bag /motion_detector/visualization/clusters $n)}" >> $L; fi
  O=LAT_mdetector_coda$w; if [ -z "$SKIP_MD" ] && [ ! -e $B/mdetector_out/$O.done ] && [ ! -e $B/mdetector_out/$O.bag.scored ]; then G=$(gate); TMPD=latency_tmp RUN_TIMEOUT=900 bash eval/baselines/mdetector/run_mdetector_coda.sh coda$w $O > /dev/null 2>&1
    echo "{\"method\":\"mdetector\",\"item\":\"coda$w\",\"gate\":\"$G\",\"lat\":$(python3 eval/scripts/analysis/ros1_latency.py $B/mdetector_out/$O.bag /m_detector/frame_out $n)}" >> $L; touch $B/mdetector_out/$O.bag.scored; fi
  rm -f $B/latency_tmp/in_coda$w.bag
done
for s in 20260519_1942 20260519_1945 20260519_1947 20260519_1949 20260519_1950 20260519_1952; do
  O=LAT_lvdot_$s; [ -e $B/lvdot_out/$O.bag.scored ] && continue
  G=$(gate); bash eval/baselines/lvdot/run_lvdot.sh $s $O > /dev/null 2>&1
  echo "{\"method\":\"lvdot\",\"item\":\"$s\",\"gate\":\"$G\",\"lat\":$(python3 eval/scripts/analysis/ros1_latency.py $B/lvdot_out/$O.bag /onboard_detector/dynamic_bboxes)}" >> $L; touch $B/lvdot_out/$O.bag.scored
done
echo "$(date +%T) ALL DONE"
