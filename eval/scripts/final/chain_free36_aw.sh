#!/bin/bash
# COMMIT=cb344a5
# The rule of 24/12 again ("one body length ago the place was seen empty": track_free_before_share 0.5 lifts the disocclusion check and the size gate), on the corrected inputs and the present base.
# Alienware, 30/12, user OK to 36 runs. A = FA: coda_v26io. B = FB: coda_v27fb = coda_v26io + the rule. Both on the windows with corrected instants (_t), same binaries, one rep, interleaved, order swapped, 9 dev + 9 validation windows (2, 3, 18: they have guided choices by now, NOT unseen).
# FIXED BEFORE ANY SCORE OF THESE RUNS. Known beforehand: tracker-only replays gave dev 3949 -> 3912, validation 4723 -> 4654 (4 windows better, 3 worse, 2 equal).
#  Score: coda_eval --ignore-order joint --grid scans, all agents.
#  ADOPTED (development base) = validation errors fall by 30 or more AND in at least 6 of 9 windows AND dev errors do not rise by more than 0.5% in the sum. The bar is that of the other chains: not lowered because the replays gave 4 of 9.
#  REJECTED = validation errors do not fall, or dev errors rise by more than 0.5%. Anything else = OPEN: stays off, more repetitions only if the user wants them.
#  Also reported, not judged: moving agents alone, and the PD state (still movable agents), with which the rule must not interfere.
COMMIT=${COMMIT:?sins commit}
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_fr36.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1
BUILD > $L/build_fr36.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; D=/home/duccio/datasets_SINS; O=$D/derived/sins_final/dev/free36_aw/coda
export DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/free36_runs.log; F=0
fail() { say "$1 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }
one() { a=$1; w=$2; it=${w/_/_t}; ROOT=inputs30_root; P=coda_v26io; [ $a = FB ] && P=coda_v27fb
  NASROOT=$D/derived/$ROOT PROF=$P TAG=$a REPS=1 NO=$O/$a RES=/tmp/unused_fr36 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/free36_runs.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -rqs "process has died" $O/$a/${it}_r1/*_logs/det.log; } && say "$a $it done" || fail "$a $it"; }
n=0
for w in 10_3 2_1 0_1 3_1 10_1 18_1 0_2 2_2 10_2 3_2 0_3 18_2 10_4 2_3 16_1 18_3 10_5 2_4; do n=$((n+1)); if [ $((n%2)) = 1 ]; then one FA $w; one FB $w; else one FB $w; one FA $w; fi; done
restore; say "ALL DONE, failures $F"
