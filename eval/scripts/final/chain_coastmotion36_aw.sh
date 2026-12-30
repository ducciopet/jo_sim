#!/bin/bash
# COMMIT=c18ec4c
# A track not seen is carried on only if its motion is proven (track_coast_needs_motion). Alienware, 30/12, user OK to 36 runs.
# coda_v22cr (A = CB) against coda_v24cm (B = CM), scans at their true instant, one rep, interleaved, order swapped. 9 dev windows (front camera corrected, frontcal_root), 9 unseen (2, 3, 18: scan80_root).
# FIXED BEFORE ANY SCORE OF THIS CHANGE (replays included). The change repairs a fault of method (a parked truck carried 10 m by the slide of its box centre), so it is judged as "does no harm and does what it says":
#  (1) unseen windows, e4 full: not more errors in the sum; (2) unseen, moving agents alone (dynamic_only): not more errors in the sum; (3) jumps of still tracks (still_jumps.py), all 18 windows: at most half.
#  All three = passed. A gain is called a gain in MOTA only if errors fall by 30 or more on the unseen windows. Dev is reported, not judged: the fault was found there (10_w3). Nothing is changed after reading the scores.
#  The dev windows 0 and 10 are scored with in_fov made again with the corrected front camera (coda_front_fov.py), both arms.
COMMIT=${COMMIT:?sins commit}
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_c36.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1
BUILD > $L/build_c36.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; D=/home/duccio/datasets_SINS; O=$D/derived/sins_final/dev/coastmotion36_aw/coda
export DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/coastmotion36_runs.log; F=0
fail() { say "$1 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }
one() { a=$1; it=$2; P=coda_v22cr; [ $a = CM ] && P=coda_v24cm; case $it in 0_*|10_*|16_*) ROOT=frontcal_root;; *) ROOT=scan80_root;; esac
  NASROOT=$D/derived/$ROOT PROF=$P TAG=$a REPS=1 NO=$O/$a RES=/tmp/unused_c36 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/coastmotion36_runs.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -rqs "process has died" $O/$a/${it}_r1/*_logs/det.log; } && say "$a $it done" || fail "$a $it"; }
n=0
for w in 10_s3 2_s1 0_s1 3_s1 10_s1 18_s1 0_s2 2_s2 10_s2 3_s2 0_s3 18_s2 10_s4 2_s3 16_s1 18_s3 10_s5 2_s4; do n=$((n+1)); if [ $((n%2)) = 1 ]; then one CB $w; one CM $w; else one CM $w; one CB $w; fi; done
restore; say "ALL DONE, failures $F"
