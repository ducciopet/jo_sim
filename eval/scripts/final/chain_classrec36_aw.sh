#!/bin/bash
# A class held in memory must have been recognised in at least 1 of 10 looks (sins 57f5dda, track_class_recognition_min_share). Alienware, 29/12, user OK to 36 runs.
# coda_v21cl (A = BA) against coda_v22cr (B = CR), windows with the scans at their true instant (scan80_root): 9 dev and 9 unseen (2, 3, 18), one rep, interleaved, order swapped.
# FIXED BEFORE THE RUNS. The 1 in 10 was read on the dev windows, so the unseen ones decide. B passes only if ALL hold on the unseen windows: (1) fewer e4 errors (full) in the sum; (2) fewer false boxes on a class in memory
# (class_looks.py: still box, last hit > 1.6 s ago, nothing annotated within 1 m); (3) the true boxes in memory lost are fewer than the false ones removed. On dev: not more errors in the sum. One rep: the base alone gave 178 and 148 errors
# on 0_w2 in two days, so a gain under 30 errors in a sum is reported as not confirmed even if the rule passes. Nothing is changed after reading the scores. A run with a dead node is a failure.
COMMIT=57f5dda
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_p36.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1
BUILD > $L/build_p36.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; D=/home/duccio/datasets_SINS; O=$D/derived/sins_final/dev/classrec36_aw/coda
export DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/classrec36_runs.log; F=0
fail() { say "$1 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }
one() { a=$1; it=$2; P=coda_v21cl; [ $a = CR ] && P=coda_v22cr
  NASROOT=$D/derived/scan80_root PROF=$P TAG=$a REPS=1 NO=$O/$a RES=/tmp/unused_p36 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/classrec36_runs.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -rqs "process has died" $O/$a/${it}_r1/*_logs/det.log; } && say "$a $it done" || fail "$a $it"; }
n=0
for w in 10_s3 2_s1 0_s1 3_s1 10_s1 18_s1 0_s2 2_s2 10_s2 3_s2 0_s3 18_s2 10_s4 2_s3 16_s1 18_s3 10_s5 2_s4; do n=$((n+1)); if [ $((n%2)) = 1 ]; then one BA $w; one CR $w; else one CR $w; one BA $w; fi; done
restore; say "ALL DONE, failures $F"
