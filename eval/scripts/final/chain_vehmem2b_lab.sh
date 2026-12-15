#!/bin/bash
# CHAIN VEHMEM2b (15/12, lab PC; user OK typed in the lab session 15/12: "Altre 3 ripetizioni dev"). Is the VM2 gain luck?
# VM2 x3 gave e3 14/27, pooled MOTA 59.8 -> 62.0 with G0 low vs the earlier G0 chains (61.4/61.5). Three more reps per arm (r4-r6)
# of the same binary (sins c9bc2c7, tracker md5 5e382308890b) and profiles (G0 = coda_v4slg, VM = coda_v5vm) on CODa dev, same NAS
# folder (dev/vehmem2/coda/<arm>/<w>_r4..r6), alternated order. Then the rule on 6 reps (54 pairs). No smoke (done in vehmem2).
# At the end sins rebuilt at paper-v2 and compared with bin_backup_paper_v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs; mkdir -p $L
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_vehmem2b.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
git -C sins checkout -q c9bc2c7 || { echo "cannot checkout sins c9bc2c7"; exit 1; }
BUILD > $L/build_vehmem2b_c9bc2c7.log 2>&1 || { echo "$(date '+%d/%m %T') build c9bc2c7 FAILED"; restore; exit 1; }
M=$(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12)
[ "$M" = 5e382308890b ] || { echo "$(date '+%d/%m %T') tracker md5 $M differs from vehmem2: stop"; restore; exit 1; }
echo "$(date '+%d/%m %T') VEHMEM2b START sins $(git -C sins rev-parse --short HEAD), tracker md5 $M"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/vehmem2; F="bash eval/scripts/final/run_final.sh"; export DRY=0 STEREO_TC=1
CR="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh"
arm() { local a=$1 k=$2; case $a in G0) P=coda_v4slg ;; VM) P=coda_v5vm ;; esac
  PROF=$P TAG=$a REPS=$k NO=$N/coda/$a RES=eval/results/dev/vehmem2/coda/$a CODA_RUN="$CR" $F coda w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1
  echo "$(date '+%d/%m %T') $a r$k done"; }
powerprofilesctl set performance
arm G0 4; arm VM 4; arm VM 5; arm G0 5; arm G0 6; arm VM 6
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') VEHMEM2b RUNS DONE"
restore; echo done > $L/vehmem2b.done
