#!/bin/bash
# Baseline latency on the laptop (the paper's latency machine), part 1 (1/12): CenterPoint CODa + SimpleTrack (UniMT stack),
# per-frame compute time on CODa 2/3/18 (same 9 windows as SINS's laptop latency), GPU, time_coda.py (= infer_coda.py
# + CUDA-synchronised timers). Same foreign-load gate as the SINS runs (foreign_load.py: CPU outside jo_sim_sins < 150%, GPU < 30%,
# 2 min). Outputs bags/latency_baselines/cp_st/ (tracks/dets CSV + .timing.csv), never the stored baseline outputs.
cd $(dirname $0)/../../..
B=$PWD/bags; D=$PWD/eval/baselines/unimt; O=$B/latency_baselines/cp_st; mkdir -p $O
until ! pgrep -f "^pigz -t" > /dev/null; do sleep 30; done     # never while the NAS image check reads the disk
FL="python3 eval/scripts/final/foreign_load.py --dt 5"
gate() { local ok=0 t0=$(date +%s); while [ $ok -lt 4 ]; do read c g <<< "$($FL)"
  if [ "${c:-999}" -lt 150 ] && [ "${g:-999}" -lt 30 ]; then ok=$((ok+1)); else ok=0; fi
  [ $(( $(date +%s) - t0 )) -ge 3600 ] && { echo loaded; return; }; [ $ok -lt 4 ] && sleep 25; done; echo quiet; }
for w in 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3; do
  [ -e $O/coda${w}_tracks.csv.timing.csv ] && { echo "done $w"; continue; }
  G=$(gate); echo "$(date +%T) $w gate=$G"
  docker run --rm --gpus all --name cp_st_latency -v $B:/bags -v $D:/jo -v /mnt/nas-imperatore:/mnt/nas-imperatore:ro -v $O:/latency \
    unimt-noetic:upstream bash -c "cd /ws && python3.10 -u /jo/time_coda.py /bags/unimt_tmp/coda$w.npz \
      /latency/coda${w}_tracks.csv /latency/coda${w}_dets.csv" > $O/coda$w.log 2>&1 || true
  echo "$G" > $O/coda$w.gate; tail -1 $O/coda$w.log
done
echo "$(date +%T) ALL DONE"
