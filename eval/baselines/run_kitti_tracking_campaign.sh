#!/bin/bash
# Dynablox and M-detector on the 21 KITTI tracking training seqs (30/11, user ok in the lab PC session), 3 reps each, for our
# e3 (camera-only). Inputs = SINS's KITTI inputs on the NAS (final_inputs/kitti: /velodyne_points, <seq>_odom, <seq>_gt.json).
# Per seq: convert once per method into bags/final_scratch/kbase/tmp_{dbx,mdet}, run Dynablox x3 (1x) then M-detector x3 (0.25x, as on CODa/DOALS),
# delete the converted inputs (scratch). Outputs bags/{dynablox,mdetector}_out/{dynablox,mdetector}K[2|3]_kitti_<seq>.bag.
# Configs: dynablox/motion_detector_kitti_tracking.yaml, mdetector/kitti_tracking.yaml. Resumable (skips .done).
# usage: run_kitti_tracking_campaign.sh [seqs ...]
D=$(cd $(dirname $0) && pwd); R=$(cd $D/../.. && pwd); B=$R/bags; K=$B/final_scratch/kbase
NI=/mnt/nas-imperatore/datasets_SINS/derived/final_inputs/kitti
export PATH=$HOME/.venvs/sins_eval/bin:$PATH SRC=final_scratch/kbase/src
SEQS=${@:-$(seq -f %04g 0 20)}
mkdir -p $K/src $K/tmp_dbx $K/tmp_mdet
for s in $SEQS; do
  for f in $s ${s}_odom ${s}_gt.json; do ln -sfn $NI/$f $K/src/$f; done
  for k in 1 2 3; do t=K; [ $k = 1 ] || t=K$k
    [ -e $B/dynablox_out/dynablox${t}_kitti_$s.done ] || TMPD=final_scratch/kbase/tmp_dbx CFG=motion_detector_kitti_tracking.yaml bash $D/dynablox/run_dynablox_coda.sh $s dynablox${t}_kitti_$s \
      || echo "$(date +%T) FAILED dynablox $t $s"; done
  for k in 1 2 3; do t=K; [ $k = 1 ] || t=K$k
    [ -e $B/mdetector_out/mdetector${t}_kitti_$s.done ] || TMPD=final_scratch/kbase/tmp_mdet CFG=kitti_tracking.yaml RATE=0.25 MD_TOPICS="/m_detector/point_out /odom_velodyne" bash $D/mdetector/run_mdetector_coda.sh $s mdetector${t}_kitti_$s --keep-input \
      || echo "$(date +%T) FAILED mdetector $t $s"; done
  rm -f $K/tmp_dbx/in_$s.bag $K/tmp_dbx/launch_$s.launch $K/tmp_mdet/in_$s.bag
  echo "$(date +%T) seq $s done"
done
echo "$(date +%T) KITTI baselines campaign complete"
