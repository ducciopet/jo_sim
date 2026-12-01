#!/bin/bash
# Baseline latency on the laptop, part 2 (1/12): the camera-LiDAR trackers EMMC (EagerMOT multi-class), DeepFusionMOT and
# EagerMOT (pedestrian), CPU, on CODa 2/3/18 (same 9 windows), with the Dell's image baselines-em:sins_em and its
# *_timing.py runners (= the accuracy runners + a per-frame timer around the tracking step). Inputs: the Dell's
# replication package (coda_tracker_inputs.tar.gz). Same foreign-load gate. Outputs bags/latency_baselines/trackers/.
cd $(dirname $0)/../../..
O=$PWD/bags/latency_baselines/trackers; I=$O/in; mkdir -p $O $I
[ -d $I/bags ] || tar xzf /mnt/nas-imperatore/datasets_SINS/derived/baselines_ext/replication_dell/coda_tracker_inputs.tar.gz -C $I --wildcards 'bags/eagermot_out/in_coda*' 'bags/deepfusionmot_out/in_coda*' 'bags/em_new_out/*'
FL="python3 eval/scripts/final/foreign_load.py --dt 5"
gate() { local ok=0 t0=$(date +%s); while [ $ok -lt 4 ]; do read c g <<< "$($FL)"
  if [ "${c:-999}" -lt 150 ] && [ "${g:-999}" -lt 30 ]; then ok=$((ok+1)); else ok=0; fi
  [ $(( $(date +%s) - t0 )) -ge 3600 ] && { echo loaded; return; }; [ $ok -lt 4 ] && sleep 25; done; echo quiet; }
for w in 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3; do
  for m in EMMC DFM EM; do
    [ -e $O/${m}_coda$w.csv.times.json ] && continue
    case $m in
      EMMC) R="eagermot/run_eagermot_coda_mc_timing.py /w/in/bags/deepfusionmot_out/in_coda$w.json" ;;
      DFM)  R="deepfusionmot/run_deepfusionmot_coda_timing.py /w/in/bags/deepfusionmot_out/in_coda$w.json" ;;
      EM)   R="eagermot/run_eagermot_jo_timing.py /w/in/bags/eagermot_out/in_coda$w.json" ;;
    esac
    G=$(gate); echo "$(date +%T) $m $w gate=$G"; echo $G > $O/${m}_coda$w.gate
    docker run --rm --name trk_latency -v $O:/w baselines-em:sins_em bash -c "cd /opt/sins/eval/baselines && python $R /w/${m}_coda$w.csv" > $O/${m}_coda$w.log 2>&1
    cmp -s $O/${m}_coda$w.csv $I/bags/em_new_out/$m/coda$w.csv && echo "  identical to the stored output" || echo "  differs from the stored output ($(diff $O/${m}_coda$w.csv $I/bags/em_new_out/$m/coda$w.csv | grep -c '^<') lines)"
  done
done
echo "$(date +%T) ALL DONE"
