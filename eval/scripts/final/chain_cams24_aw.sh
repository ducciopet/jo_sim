#!/bin/bash
# COMMIT=a18ce2e
# Do two cameras do worse than one? (LOQ, paper-v2, 30/12: on sequences 0 and 10 ZED alone +5.1 MOTA, stereo alone +2.3, 6 of 8 windows each.) Alienware, 30/12, user OK to 24 runs.
# coda_v26io on the windows with corrected instants (_t): BO = both cameras, ZE = front ZED alone, ST = stereo alone. 8 windows with a front camera, one rep, interleaved, order rotated.
# FIXED BEFORE ANY SCORE. e4, --grid scans, two sums: every agent scored (full) and moving agents alone. in_fov is the ANNOTATION's (front camera), the same in the three arms.
#  "Two cameras do worse" is CONFIRMED against an arm if BO has at least 2% more errors in the sum AND more errors in at least 6 of 8 windows; NOT CONFIRMED if BO has fewer or equal errors in the sum; otherwise OPEN.
#  In every case the sum is also given without the window that weighs most. If confirmed, the cause is looked for on these runs (which objects), nothing is tuned.
COMMIT=${COMMIT:?sins commit}
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_c24.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1
BUILD > $L/build_c24.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; D=/home/duccio/datasets_SINS; O=$D/derived/sins_final/dev/cams24_aw/coda
export DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/cams24_runs.log; F=0
fail() { say "$1 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }
one() { a=$1; it=${2/_/_t}; SO="STEREO=1 STEREO_TC=1"; Q=run_coda.sh; [ $a = ZE ] && SO=""; [ $a = ST ] && SO="$SO STEREO_ONLY=1" && Q=run_coda_stereo_only.sh
  NASROOT=$D/derived/inputs30_root PROF=coda_v26io TAG=$a REPS=1 NO=$O/$a RES=/tmp/unused_c24 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' $SO bash /home/ros/bags/replay/$Q" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/cams24_runs.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -rqs "process has died" $O/$a/${it}_r1/*_logs/det.log; } && say "$a $it done" || fail "$a $it"; }
n=0
for w in 10_3 0_1 10_1 0_2 10_2 0_3 10_4 10_5; do case $((n%3)) in 0) A="BO ZE ST";; 1) A="ZE ST BO";; 2) A="ST BO ZE";; esac; n=$((n+1)); for a in $A; do one $a $w; done; done
restore; say "ALL DONE, failures $F"
