#!/bin/bash
# CHAIN NOCUT on the DELL (detection-first step 1c, user OK 3/12 in the laptop session; the RUNS need the user's OK typed in
# the DELL session). Accuracy only. Starts after chain_shapemem_dell.sh, reuses its B0 x3 (same machine) as the reference.
# Code: sins det-lateleaf-nocut 94ef564 = det-maskmerge f137a30 (mask merge + late-leaf static check) + fusion_late_leaves_no_cut.
# With every switch off it is paper-v2 like c997aeb (the Dell B0 binary): both only add code behind default-off switches.
# Arm NC = profile coda_v2nc: yolo_leaf_mask_merge + fusion_late_leaves_static_check + fusion_late_leaves_no_cut. 27 runs, ~3.5 h.
# Gate (laptop scores it): det_quality in FOV vs the noise floor - vehicles fragmented must drop AND persons in FOV must stay
# inside their floor (fragmented 4.9-6.3, one_good 14.1-14.5); only then the e3 rule 19/27 + no veto vs the Dell B0.
set -u
cd ~/Desktop/jo_sim_sins
while pgrep -f "[c]hain_shapemem_dell.sh" >/dev/null; do sleep 60; done
export NASROOT=${NASROOT:-/mnt/konstanz/datasets_SINS}
[ -d $NASROOT/derived ] || { echo "FAILED NAS not at $NASROOT"; exit 1; }
git pull -q --rebase --autostash || true
git -C sins fetch -q origin && git -C sins checkout -q det-lateleaf-nocut && git -C sins merge -q --ff-only origin/det-lateleaf-nocut || { echo "FAILED checkout"; exit 1; }
[ "$(git -C sins rev-parse --short HEAD)" = 94ef564 ] || { echo "FAILED sins not at 94ef564"; exit 1; }
echo "$(date '+%d/%m %T') NOCUT BUILD sins $(git -C sins rev-parse --short HEAD)"
docker exec jo_sim_sins bash -c 'source /opt/ros/jazzy/setup.bash && cd /home/ros && colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda 2>&1 | grep -E "error|Finished|Failed"' | tee bags/final_scratch/logs/nocut_build.log
grep -q "Finished" bags/final_scratch/logs/nocut_build.log && ! grep -q "error" bags/final_scratch/logs/nocut_build.log || { echo "FAILED build"; exit 1; }
python3 eval/configs/sins/make_cfg.py coda_v2nc
docker cp sins/cfg/coda_v2nc jo_sim_sins:/home/ros/local_install/sins/share/sins/cfg/ 2>/dev/null || true
N=$NASROOT/derived/sins_final/dev/shapemem_dell; F="bash eval/scripts/final/run_final.sh"; export DRY=${DRY:-0}
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"
echo "$(date '+%d/%m %T') NOCUT START host $(hostname) md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/preprocessing_node /home/ros/build/sins/dbscan_detector_node | cut -c1-12 | tr '\n' ' ')"
for r in 1 2 3; do echo "$(date '+%d/%m %T') NOCUT NC r$r"
  PROF=coda_v2nc TAG=NC REPS=$r NO=$N/coda/NC RES=eval/results/dev/shapemem_dell/coda/NC $F coda $W; done
echo "$(date '+%d/%m %T') NOCUT DONE"
