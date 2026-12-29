#!/bin/bash
# Small clusters kept where a published agent is expected (sins 3c4af24, small_cluster_track_margin 0.3). Alienware, 29/12, user OK to 36 runs.
# coda_v22cr (A = SB) against coda_v23sc (B = SC), scans at their true instant, one rep, interleaved, order swapped. 9 dev windows with the front camera's calibration corrected (frontcal_root), 9 unseen (2, 3, 18: no front camera, scan80_root).
# FIXED BEFORE THE RUNS. The unseen windows decide. B passes only if ALL hold there (e4, full): (1) not more errors in the sum; (2) fewer missed rows (FN); (3) the false rows (FP) added are fewer than the missed rows removed. On dev: not more errors in the sum.
# The direct gain has a ceiling of about 54 rows on dev, so a gain under 30 errors is reported as not confirmed even if the rule passes; the reason to adopt it is then the method, and that is the user's choice. Nothing is changed after reading the scores.
# SECOND READING, no run more: SB on dev against CR of smallbox36_aw (same code and profile, this morning, CODa's own front calibration) = effect of the calibration. Control for the day: SB against CR on the 10 windows without front camera (16_s1 and the unseen).
# The corrected calibration is kept whatever the scores say: it comes from the images alone (error 1.3-2.4 px against 17-29, front_calib_joint.py). The scores only say what it is worth.
COMMIT=3c4af24
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_q36.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1
BUILD > $L/build_q36.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; D=/home/duccio/datasets_SINS; O=$D/derived/sins_final/dev/smallbox36_aw/coda
export DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/smallbox36_runs.log; F=0
fail() { say "$1 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }
one() { a=$1; it=$2; P=coda_v22cr; [ $a = SC ] && P=coda_v23sc; case $it in 0_*|10_*|16_*) ROOT=frontcal_root;; *) ROOT=scan80_root;; esac
  NASROOT=$D/derived/$ROOT PROF=$P TAG=$a REPS=1 NO=$O/$a RES=/tmp/unused_q36 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/smallbox36_runs.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -rqs "process has died" $O/$a/${it}_r1/*_logs/det.log; } && say "$a $it done" || fail "$a $it"; }
n=0
for w in 10_s3 2_s1 0_s1 3_s1 10_s1 18_s1 0_s2 2_s2 10_s2 3_s2 0_s3 18_s2 10_s4 2_s3 16_s1 18_s3 10_s5 2_s4; do n=$((n+1)); if [ $((n%2)) = 1 ]; then one SB $w; one SC $w; else one SC $w; one SB $w; fi; done
restore; say "ALL DONE, failures $F"
