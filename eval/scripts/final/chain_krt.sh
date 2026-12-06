#!/bin/bash
# K2 / U3 (user decision 5/12, OK in the lab session 6/12): KITTI real-time variant v2pbjgft as the declared KITTI profile.
# 3 fresh reps on the lab PC with the paper-v2 KITTI finals' harness (run_final.sh: gate, requeue, sanity, manifests, e3 40 m /
# state / pdprev / sins_to_kitti scoring), sins kitti-rt-leafjump f82f5d4 (= paper-v2 with every new switch off: identity check
# 2/12, eval/results/kitti_rt_probe/identity_check.md). Profile kitti_tracking_v2pbjgft = kitti_tracking_v2 + downsample_threshold
# 20000 + downsample_leaf_jump + ground_grid_flat_cells + preproc_pass_timing (log only), as the laptop's 1-rep probe.
# Tag KRT -> NAS sins_final_v2/kitti_rt, eval/results/final_v2/kitti_rt. At the end sins is rebuilt at paper-v2 (220a266).
cd /home/punk-opc/Desktop/jo_sim_sins
[ "$(git -C sins rev-parse --short=7 HEAD)" = f82f5d4 ] || { echo "sins is not at f82f5d4: stop"; exit 1; }
L=bags/final_scratch/logs; echo "$(date '+%d/%m %T') KRT START"
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
powerprofilesctl set performance
DRY=0 TAG=KRT REPS="1 2 3" PROF=kitti_tracking_v2pbjgft NO=/mnt/nas-imperatore/datasets_SINS/derived/sins_final_v2/kitti_rt \
  RES=eval/results/final_v2/kitti_rt bash eval/scripts/final/run_final.sh kitti $(seq -f '%04g' 0 20)
rc=$?
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') KRT RUNS END rc=$rc"
git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_krt.log 2>&1 && echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD))" \
  || echo "$(date '+%d/%m %T') REBUILD paper-v2 FAILED"
echo "$(date '+%d/%m %T') KRT DONE" > $L/krt.done
