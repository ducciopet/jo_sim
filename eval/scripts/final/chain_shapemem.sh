#!/bin/bash
# CHAIN SHAPEMEM (user 3/12 "procedi come credi"): tracker track_shape_memory (sins shape-memory c997aeb, default off).
# Waits for CHAIN LATELEAF, builds the shape-memory branch (= det-maskmerge f137a30 + shape memory; preprocessing and
# fusion switches stay off in this profile), runs CODa dev SM x3 against the FOVEXIT B0 x3 of 2/12 (same laptop, same
# paper-v2 profile), then restores the paper-v2 binaries and the det-maskmerge checkout.
# Gate: output fragmentation (det_quality on /sins/tracker/tracks), e3 rule 19/27 + no veto, and the FP kill criterion
# (seq 0/10 FP <= B0 767/3159 pooled, FN not worse; fp_split.py).
set -u
cd ~/Desktop/jo_sim_sins
while pgrep -f "[c]hain_lateleaf.sh" >/dev/null || pgrep -f "[c]hain_maskmerge.sh" >/dev/null; do sleep 60; done
L=/home/ros/local_install/sins/lib/sins; B=/home/ros/build/sins
restore() { docker exec jo_sim_sins bash -c "cp -p $L/preprocessing_node.paper_v2_220a266 $B/preprocessing_node && cp -p $L/dbscan_detector_node.paper_v2_backup $B/dbscan_detector_node && cp -p $L/tracker_node.before_fovexit $B/tracker_node && md5sum $B/preprocessing_node $B/dbscan_detector_node $B/tracker_node"; git -C sins checkout -q det-maskmerge; }
git -C sins checkout -q shape-memory || { echo "FAILED checkout"; exit 1; }
echo "$(date '+%d/%m %T') SHAPEMEM BUILD sins $(git -C sins rev-parse --short HEAD)"
docker exec jo_sim_sins bash -c 'source /opt/ros/jazzy/setup.bash && cd /home/ros && colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda 2>&1 | grep -E "error|Finished|Failed"' | tee bags/final_scratch/logs/shapemem_build.log
grep -q "Finished" bags/final_scratch/logs/shapemem_build.log && ! grep -q "error" bags/final_scratch/logs/shapemem_build.log || { echo "FAILED build"; restore; exit 1; }
docker exec jo_sim_sins bash -c "cp -p $B/tracker_node $L/tracker_node.shapemem_c997aeb"
docker cp sins/cfg/coda_v2sm jo_sim_sins:/home/ros/local_install/sins/share/sins/cfg/ 2>/dev/null || true
echo "$(date '+%d/%m %T') SHAPEMEM START md5 $(docker exec jo_sim_sins md5sum $B/preprocessing_node $B/dbscan_detector_node $B/tracker_node | cut -c1-12 | tr '\n' ' ')"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/shapemem; F="bash eval/scripts/final/run_final.sh"; export DRY=0
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"
for r in 1 2 3; do PROF=coda_v2sm TAG=SM REPS=$r NO=$N/coda/SM RES=eval/results/dev/shapemem/coda/SM $F coda $W; done
restore
echo "$(date '+%d/%m %T') SHAPEMEM DONE, paper-v2 binaries restored"
