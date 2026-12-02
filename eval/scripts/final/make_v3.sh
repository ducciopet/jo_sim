#!/bin/bash
# PREPARED 2/12, NOT RUN: builds the paper-v3 profiles IF the user adopts a FOV-exit fix on 3/12 (decision on CODa dev, fovexit_cmp.py).
# usage: bash eval/scripts/final/make_v3.sh <FP|EF|EM>   -> eval/configs/sins/<base>_v3/overrides.yaml + sins/cfg/<base>_v3 (make_cfg.py)
# v3 = paper-v2 profile + the adopted fix (same switch values as in the A/B) ; KITTI also keeps the real-time budget rule (v2pbjgft).
set -e; cd ~/Desktop/jo_sim_sins
case $1 in
  FP) FIX='      track_footprint_assoc_margin: 0.15\n' ;;
  EM) FIX='      track_edge_motion: true\n' ;;
  EF) FIX='      track_edge_motion: true\n      track_footprint_assoc_margin: 0.15\n' ;;
  *) echo "usage: make_v3.sh FP|EF|EM"; exit 1 ;;
esac
for b in coda_vjsye2i2pcar1lccbma_v2:coda_vjsye2i2pcar1lccbma_v3 kitti_tracking_v2pbjgft:kitti_tracking_v3 doals_v2:doals_v3 jrdb_v2:jrdb_v3 lab_ucar1lccbma_v2:lab_ucar1lccbma_v3; do
  base=${b%%:*}; new=${b##*:}; mkdir -p eval/configs/sins/$new
  { echo "# paper-v3 (user decision 3/12): $base + FOV-exit fix arm $1 (chain FOVEXIT, CODa dev x3). Needs sins fovexit-fix (5bd56cb or its tag paper-v3)."
    echo "base: $base"; echo "files:"; echo "  tracker.yaml:"; echo "    tracker_node:"; printf "$FIX"; } > eval/configs/sins/$new/overrides.yaml
  python3 eval/configs/sins/make_cfg.py $new > /dev/null && echo "made $new"
done
