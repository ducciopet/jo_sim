#!/bin/bash
# CHAIN VEHBOX (14/12, lab PC; NEEDS the user's OK typed in the lab session). One box per vehicle on the new base: re-test of three
# EXISTING tracker switches, each alone, against G0 = coda_v4slg (on-time scan leaf + gated cut, adopted 14/12). Seq 10 on the
# time-corrected stereo bags (STEREO_TC=1, adopted 14/12). Motivation: S10 IDSW +32 = duplicate tracks on two vehicles (a fragment
# track inside a moving car, two alternating tracks on a parked car), eval/results/dev/seq10tc/SUMMARY.md.
#   FM = coda_v4sgfm  track_fragment_merge_margin 0.3 (pieces inside a MOVING track's predicted footprint merged before association)
#   AP = coda_v4sgap  track_absorb_pieces (unmatched piece joins the matched one when they form one rigid body)
#   SA = coda_v4sgsa  track_shape_assoc (C2a: still track associated on the ground it occupied)
# sins v4-cutgate fa7e229 (binary = 608c0bf, profiles only added). CODa dev 9 windows x3, arm order rotated per rep.
# Decision per arm vs G0: e3 sign test 19/27 + no per-seq veto, IDSW and FP reported. At the end sins rebuilt at paper-v2.
cd /home/punk-opc/Desktop/jo_sim_sins
L=bags/final_scratch/logs; mkdir -p $L
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j6 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { git -C sins checkout -q paper-v2 && BUILD > $L/build_back_paper_v2_vehbox.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c 'cd /home/ros/bags/final_scratch/bin_backup_paper_v2 && for f in *_node; do cmp -s $f /home/ros/build/sins/$f || echo $f; done')
  echo "$(date '+%d/%m %T') sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
# (pull jo_sim BEFORE launching this script)
cp eval/scripts/run_coda.sh bags/replay/run_coda.sh.new && mv bags/replay/run_coda.sh.new bags/replay/run_coda.sh
git -C sins fetch -q origin && git -C sins checkout -q fa7e229 || { echo "cannot checkout sins fa7e229"; exit 1; }
BUILD > $L/build_vehbox_fa7e229.log 2>&1 || { echo "build fa7e229 FAILED"; restore; exit 1; }
echo "$(date '+%d/%m %T') VEHBOX START sins $(git -C sins rev-parse --short HEAD), detector md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/dbscan_detector_node | cut -c1-12), tracker md5 $(docker exec jo_sim_sins md5sum /home/ros/build/sins/tracker_node | cut -c1-12)"
N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/vehbox; F="bash eval/scripts/final/run_final.sh"; export DRY=0 STEREO_TC=1
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"
arm() { case $1 in G0) P=coda_v4slg ;; FM) P=coda_v4sgfm ;; AP) P=coda_v4sgap ;; SA) P=coda_v4sgsa ;; esac
  PROF=$P TAG=$1 REPS=$2 NO=$N/coda/$1 RES=eval/results/dev/vehbox/coda/$1 CODA_RUN="STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" $F coda $W
  echo "$(date '+%d/%m %T') $1 r$2 done"; }
powerprofilesctl set performance
arm G0 1; arm FM 1; arm AP 1; arm SA 1
arm SA 2; arm G0 2; arm FM 2; arm AP 2
arm AP 3; arm SA 3; arm G0 3; arm FM 3
powerprofilesctl set balanced
echo "$(date '+%d/%m %T') VEHBOX RUNS DONE"
restore; echo done > $L/vehbox.done
