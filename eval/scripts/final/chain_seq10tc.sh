#!/bin/bash
# Seq 10 without its own profile (14/12, user: "parti con il profilo per la seq 10", laptop free until 17:30): the stereo time error of
# seq 10 is corrected in the INPUT (coda10_<w>_stereo_tc, +0.38 s measured GT-free, eval/datasets/convert_coda10_stereo_tc.sh) and the
# single profile coda_v4slg runs everywhere. A/B x3 on 10_w1..w5: P = coda_v4slg10 (image_time_offset 0.4) on the original stereo bags
# (the adopted V7e setup) vs T = coda_v4slg on the corrected bags. Starts after the latency chain; reps interleaved P/T; no pair started that would end after 17:30.
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/seq10tc
W="10_w1 10_w2 10_w3 10_w4 10_w5"
while kill -0 ${WAITPID:-0} 2>/dev/null; do sleep 30; done
until grep -q "tc done" bags/coda/convert10_tc.log 2>/dev/null; do sleep 30; done
echo "$(date +%T) start"
for k in 1 2 3; do
  # laptop free until 17:30 (user): a P/T pair of 10 runs takes ~50 min, start it only if it ends in time
  [ $(( $(date -d 17:30 +%s) - $(date +%s) )) -lt 3000 ] && { echo "$(date +%T) stop before r$k: would pass 17:30"; break; }
  DRY=0 TAG=S10P REPS=$k PROF=coda_v4slg10 NO=$N/P RES=eval/results/dev/seq10tc/P bash eval/scripts/final/run_final.sh coda $W || exit 1
  echo "$(date +%T) P r$k done"
  DRY=0 TAG=S10T REPS=$k PROF=coda_v4slg NO=$N/T RES=eval/results/dev/seq10tc/T \
    CODA_RUN="STEREO=1 STEREO_SUFFIX=_stereo_tc bash /home/ros/bags/replay/run_coda.sh" bash eval/scripts/final/run_final.sh coda $W || exit 1
  echo "$(date +%T) T r$k done"
done
echo "$(date +%T) ALL DONE"
