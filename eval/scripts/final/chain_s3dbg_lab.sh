#!/bin/bash
# S3DBG (16/12 evening; user OK typed in the lab session, request from the LOQ session): ONE diagnostic run, CODa 16_w1, 1 rep,
# sins f38910f with the SM3 profile coda_v6sml plus the tracker per-track CSV (track_debug_csv). Measurement, not an A/B.
# Throwaway profile copy sins/cfg/coda_v6smldbg (untracked; moved to bags/final_scratch afterwards); coda_v6sml untouched.
# Same pipeline as chain_stillmem3_lab.sh (STEREO=1 STEREO_TC=1, run_final.sh coda). At the end, sins is rebuilt at paper-v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs; mkdir -p $L
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { mv sins/cfg/coda_v6smldbg bags/final_scratch/cfg_coda_v6smldbg_1612 2>/dev/null
  git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_s3dbg.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
CSV=dbg_S3dbg_16_w1.csv
git -C sins checkout -q f38910f || { echo "cannot checkout sins f38910f"; exit 1; }
rm -rf sins/cfg/coda_v6smldbg; cp -r sins/cfg/coda_v6sml sins/cfg/coda_v6smldbg
sed -i "s#^  ros__parameters:#  ros__parameters:\n    track_debug_csv: \"/home/ros/bags/coda/runs/$CSV\"  \# coda_v6smldbg (throwaway, 16/12)#" sins/cfg/coda_v6smldbg/tracker.yaml
grep -q track_debug_csv sins/cfg/coda_v6smldbg/tracker.yaml || { echo "csv param not set"; restore; exit 1; }
BUILD > $L/build_s3dbg_f38910f.log 2>&1 || { echo "build FAILED"; restore; exit 1; }
M=$(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12)
echo "$(date '+%d/%m %T') S3DBG START sins $(git -C sins rev-parse --short HEAD), tracker md5 $M"
[ "$M" = 31c957ab1d56 ] || { echo "tracker md5 differs from the S3 runs: stop"; restore; exit 1; }
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/stillmem3; export DRY=0 STEREO_TC=1
powerprofilesctl set performance
PROF=coda_v6smldbg TAG=S3dbg REPS=1 NO=$N/coda/S3dbg RES=eval/results/dev/stillmem3/coda/S3dbg \
  CODA_RUN="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" bash eval/scripts/final/run_final.sh coda 16_w1
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') S3DBG RUN DONE"
if [ -s bags/coda/runs/$CSV ]; then cp bags/coda/runs/$CSV $N/coda/S3dbg/16_w1_r1_tracks.csv && cmp -s bags/coda/runs/$CSV $N/coda/S3dbg/16_w1_r1_tracks.csv && echo "csv copied: $N/coda/S3dbg/16_w1_r1_tracks.csv ($(wc -l < bags/coda/runs/$CSV) lines)"; else echo "CSV MISSING"; fi
restore; echo done > $L/s3dbg.done
