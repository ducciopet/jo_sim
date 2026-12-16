#!/bin/bash
# CHAIN STILLMEM2 (16/12, second round after the pdprev seq 0 diagnosis: surface = cells hit twice, absorb only inside the shape, never the view of another established track;, lab PC; NEEDS the user OK, given in the laptop session). sins v6-stillmem2 2ec9440: track_still_memory
# Arm tag S2 (not SM): the SM runs of 16/12 left SM_* .done markers in bags/coda/runs that would skip these runs.
# (default off) = multi-view shape memory of still objects (LiDAR points of a still track in a 2D voxel grid, odom frame): pieces on
# the remembered surface become ONE detection with the whole shape; a partial view that registers onto the memory only after a
# >= 0.4 m shift is the shape moving (also out of FOV) and, 3 ticks in a row, releases the memory.
# G0 = coda_v4slg vs SM = coda_v6sm, same binary. G0 reps 1 2 3 4 6 of dev/vehmem2 are reused (same profile, the new code is
# behind a switch that is off): here only one fresh G0 rep (r7) to check it falls inside their spread.
# 1. SMOKE: SM rep 1 on 10_w3 (9.8 m truck out of FOV) and 10_w4; stop if the build fails or 'still memory:' counters stay 0.
# 2. SM x5 (G0 = dev/vehmem2 reps 1 2 3 4 6, no fresh G0: SM r7 check passed), CODa dev 9 windows (seq 10 STEREO_TC=1). Decision: e3 sign test on 45 pairs (same p as 19/27) + no per-seq veto.
# At the end sins rebuilt at paper-v2 and compared with bin_backup_paper_v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs; mkdir -p $L
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_stillmem2.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins fetch -q origin && git -C sins checkout -q 2ec9440 || { echo "cannot checkout sins 2ec9440"; exit 1; }
BUILD > $L/build_stillmem2_2ec9440.log 2>&1 || { echo "$(date '+%d/%m %T') build 2ec9440 FAILED (see $L/build_stillmem2_2ec9440.log)"; restore; exit 1; }
echo "$(date '+%d/%m %T') STILLMEM2 START sins $(git -C sins rev-parse --short HEAD), tracker md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12)"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/stillmem2; F="bash eval/scripts/final/run_final.sh"; export DRY=0 STEREO_TC=1
CR="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh"
arm() { local a=$1 k=$2; shift 2; case $a in G0) P=coda_v4slg ;; S2) P=coda_v6sm ;; esac
  PROF=$P TAG=$a REPS=$k NO=$N/coda/$a RES=eval/results/dev/stillmem2/coda/$a CODA_RUN="$CR" $F coda ${@:-w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1}
  echo "$(date '+%d/%m %T') $a r$k done"; }
powerprofilesctl set performance
arm S2 1 10_w3 10_w4
C=$(for f in $N/coda/S2/10_w{3,4}_r1/S2_*_logs/det.log; do grep -oE 'still memory: [0-9]+ boxes given the remembered shape, [0-9]+ extra pieces absorbed, [0-9]+ releases' $f | tail -1; done)
echo "$(date '+%d/%m %T') smoke counters: $C"
if ! echo "$C" | grep -qE 'memory: [1-9]'; then echo "$(date '+%d/%m %T') EARLY STOP: mechanism not reached"; powerprofilesctl set balanced; restore; echo stop > $L/stillmem2.done; exit 0; fi
arm S2 1; arm S2 2; arm S2 3; arm S2 4; arm S2 5
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') STILLMEM2 RUNS DONE"
restore; echo done > $L/stillmem2.done
