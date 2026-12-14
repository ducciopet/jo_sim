#!/bin/bash
# CHAIN VEHMEM (14/12, lab PC, after VB; NEEDS its own user OK). sins v5-vehmem fe97a8b: track_vehicle_memory (default off) =
# multi-view vehicle size memory from mask-backed views; (a) pieces inside the remembered heading-oriented footprint merged before
# association, (b) duplicate tracks inside a vehicle retired. G0 = coda_v4slg vs VM = coda_v5vm, same binary.
# 1. SMOKE (compile + mechanism): 10_w4 and 10_w1 VM rep 1; stop if the build fails or 'vehicle memory:' counters stay 0.
# 2. A/B x3 CODa dev 9 windows (seq 10 STEREO_TC=1). Decision: e3 sign test 19/27 + no per-seq veto; IDSW, FP reported.
# At the end sins rebuilt at paper-v2 and compared with bin_backup_paper_v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs; mkdir -p $L
while [ ! -e $L/vehbox.done ]; do sleep 60; done
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_vehmem.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins fetch -q origin && git -C sins checkout -q fe97a8b || { echo "cannot checkout sins fe97a8b"; exit 1; }
BUILD > $L/build_vehmem_fe97a8b.log 2>&1 || { echo "$(date '+%d/%m %T') build fe97a8b FAILED (see $L/build_vehmem_fe97a8b.log)"; restore; exit 1; }
echo "$(date '+%d/%m %T') VEHMEM START sins $(git -C sins rev-parse --short HEAD), tracker md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12)"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/vehmem; F="bash eval/scripts/final/run_final.sh"; export DRY=0 STEREO_TC=1
CR="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh"
arm() { local a=$1 k=$2; shift 2; case $a in G0) P=coda_v4slg ;; VM) P=coda_v5vm ;; esac
  PROF=$P TAG=$a REPS=$k NO=$N/coda/$a RES=eval/results/dev/vehmem/coda/$a CODA_RUN="$CR" $F coda ${@:-w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1}
  echo "$(date '+%d/%m %T') $a r$k done"; }
powerprofilesctl set performance
arm VM 1 10_w4 10_w1
C=$(for f in $N/coda/VM/10_w{4,1}_r1/VM_*_logs/det.log; do grep -oE 'vehicle memory: [0-9]+ pieces merged into a remembered vehicle, [0-9]+ duplicate' $f | tail -1; done)
echo "$(date '+%d/%m %T') smoke counters: $C"
if ! echo "$C" | grep -qE 'memory: [1-9]|, [1-9][0-9]* duplicate'; then echo "$(date '+%d/%m %T') EARLY STOP: mechanism not reached"; powerprofilesctl set balanced; restore; echo stop > $L/vehmem.done; exit 0; fi
arm VM 1; arm G0 1; arm G0 2; arm VM 2; arm VM 3; arm G0 3
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') VEHMEM RUNS DONE"
restore; echo done > $L/vehmem.done
