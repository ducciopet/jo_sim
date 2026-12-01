#!/bin/bash
# Laptop baseline latency, part 1b (overnight 1-2/12): M-detector diagnostic on CODa 2_w1 at RATE 0.5 (does it publish at all?),
# then Dynablox and M-detector (1x) on the 6 JRDB sequences, end to end like SINS. Same gate. New output names only.
cd $(dirname $0)/../../..
B=$PWD/bags; R=eval/results/latency_laptop/baselines; L=$R/ros1_latency.jsonl
FL="python3 eval/scripts/final/foreign_load.py --dt 5"
gate() { local ok=0 t0=$(date +%s); while [ $ok -lt 4 ]; do read c g <<< "$($FL)"
  if [ "${c:-999}" -lt 150 ] && [ "${g:-999}" -lt 30 ]; then ok=$((ok+1)); else ok=0; fi
  [ $(( $(date +%s) - t0 )) -ge 3600 ] && { echo loaded; return; }; [ $ok -lt 4 ] && sleep 25; done; echo quiet; }
nscans() { python3 -c "import yaml;i=yaml.safe_load(open('$1/metadata.yaml'))['rosbag2_bagfile_information'];print([t['message_count'] for t in i['topics_with_message_count'] if t['topic_metadata']['name']=='$2'][0])" 2>/dev/null; }
lat() { python3 eval/scripts/analysis/ros1_latency.py "$@" 2>/dev/null || echo null; }
# 1. M-detector diagnostic (not a latency figure)
O=LAT_mdetector_r05_coda2_w1; if [ ! -e $B/mdetector_out/$O.bag.scored ]; then G=$(gate); RATE=0.5 TMPD=latency_tmp RUN_TIMEOUT=1200 bash eval/baselines/mdetector/run_mdetector_coda.sh coda2_w1 $O > /dev/null 2>&1
  echo "{\"method\":\"mdetector_rate0.5_diag\",\"item\":\"coda2_w1\",\"gate\":\"$G\",\"lat\":$(lat $B/mdetector_out/$O.bag /m_detector/frame_out 400)}" >> $L; touch $B/mdetector_out/$O.bag.scored; rm -f $B/latency_tmp/in_coda2_w1.bag; fi
# 2. JRDB
for s in forbes huangb packard2 tressider2 clark0 clark1; do
  n=$(nscans $B/jrdb/$s /velodyne_points)
  O=LAT_dynablox_jrdb_$s; if [ ! -e $B/dynablox_out/$O.bag.scored ]; then G=$(gate); TMPD=latency_tmp RUN_TIMEOUT=1200 bash eval/baselines/dynablox/run_dynablox_jrdb.sh $s $O > /dev/null 2>&1
    echo "{\"method\":\"dynablox\",\"item\":\"jrdb_$s\",\"gate\":\"$G\",\"lat\":$(lat $B/dynablox_out/$O.bag /motion_detector/visualization/clusters $n)}" >> $L; touch $B/dynablox_out/$O.bag.scored; fi
  O=LAT_mdetector_jrdb_$s; if [ ! -e $B/mdetector_out/$O.bag.scored ]; then G=$(gate); TMPD=latency_tmp RUN_TIMEOUT=1200 bash eval/baselines/mdetector/run_mdetector_jrdb.sh $s $O > /dev/null 2>&1
    echo "{\"method\":\"mdetector\",\"item\":\"jrdb_$s\",\"gate\":\"$G\",\"lat\":$(lat $B/mdetector_out/$O.bag /m_detector/frame_out $n)}" >> $L; touch $B/mdetector_out/$O.bag.scored; fi
  rm -f $B/latency_tmp/in_$s.bag $B/latency_tmp/in_jrdb_$s.bag
done
echo "$(date +%T) ALL DONE"
