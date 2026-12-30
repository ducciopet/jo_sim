#!/bin/bash
# COMMIT=a18ce2e
# Inputs at their measured instants (coda_true_instants.py) and detections/masks at the real instant of their image (coda_v26io). Alienware, 30/12, user OK to 36 runs.
# A = IA: coda_v22cr on the present windows (_s). B = IB: coda_v26io on the corrected windows (_t). One rep, interleaved, order swapped, 9 dev + 9 unseen windows.
# FIXED BEFORE ANY SCORE. Correct inputs are a requirement (user, 30/12), not something a score decides: the corrected windows and the pairing are kept unless they do harm.
#  Score: coda_eval --ignore-order joint --grid scans (annotated scans only), in_fov with the corrected front camera, both arms.
#  HARM = on the unseen windows errors rise by more than 1% in the sum: then the cause is looked for before anything is adopted.
#  GAIN (the word may be used) = unseen errors fall by 30 or more AND in at least 6 of 9 windows. Anything else = no measurable difference. Dev is reported, not judged.
#  Also reported: moving agents alone, latency, offsets measured online by SINS (expected near 0 in B). The two changes are tested together: no claim on one of them alone.
COMMIT=${COMMIT:?sins commit}
L=bags/final_scratch/logs; BK=bags/final_scratch/bin_backup_aw_paper_v2; say() { echo "$(date '+%d/%m %T') $*"; }
BUILD() { docker exec jo_sim_sins bash -lc 'source /opt/ros/jazzy/setup.bash; cd /home/ros && MAKEFLAGS=-j8 colcon build --packages-select sins --symlink-install --install-base /home/ros/local_install --parallel-workers 3 --cmake-args -DCUDAToolkit_ROOT=/usr/local/cuda'; }
restore() { powerprofilesctl set balanced; git -C sins checkout -q 220a266 && BUILD > $L/build_back_paper_v2_i36.log 2>&1
  bad=$(docker exec jo_sim_sins bash -c "cd /home/ros/$BK && for f in *_node; do cmp -s \$f /home/ros/build/sins/\$f || echo \$f; done")
  say "sins rebuilt at paper-v2 ($(git -C sins rev-parse --short HEAD)); nodes differing from the backup: ${bad:-none}"; }
[ -z "$(git -C sins status --porcelain -uno)" ] && [ -e $BK/tracker_node ] || { say "precondition failed"; exit 1; }
git -C sins checkout -q $COMMIT || exit 1
BUILD > $L/build_i36.log 2>&1 || { say "build FAILED"; restore; exit 1; }
say "START sins $(git -C sins rev-parse --short HEAD)"; D=/home/duccio/datasets_SINS; O=$D/derived/sins_final/dev/inputs36_aw/coda
export DRY=0 STEREO_TC=1 NOSCORE=1; powerprofilesctl set performance; : > $L/inputs36_runs.log; F=0
fail() { say "$1 FAILED"; F=$((F+1)); [ $F -lt 4 ] || { say "4 failures, stop"; restore; exit 1; }; }
one() { a=$1; w=$2; if [ $a = IA ]; then P=coda_v22cr; it=${w/_/_s}; case $w in 0_*|10_*|16_*) ROOT=frontcal_root;; *) ROOT=scan80_root;; esac; else P=coda_v26io; it=${w/_/_t}; ROOT=inputs30_root; fi
  NASROOT=$D/derived/$ROOT PROF=$P TAG=$a REPS=1 NO=$O/$a RES=/tmp/unused_i36 \
  CODA_RUN="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_lo.xml PLAY_DELAY=2 ADAPTER_ARGS='-p publish_cloud:=false' STEREO_ARGS='-p info_first:=true' STEREO=1 STEREO_TC=1 bash /home/ros/bags/replay/run_coda.sh" \
    bash eval/scripts/final/run_final.sh coda $it >> $L/inputs36_runs.log 2>&1; rc=$?
  { [ $rc = 0 ] && ! grep -rqs "process has died" $O/$a/${it}_r1/*_logs/det.log; } && say "$a $it done" || fail "$a $it"; }
n=0
for w in 10_3 2_1 0_1 3_1 10_1 18_1 0_2 2_2 10_2 3_2 0_3 18_2 10_4 2_3 16_1 18_3 10_5 2_4; do n=$((n+1)); if [ $((n%2)) = 1 ]; then one IA $w; one IB $w; else one IB $w; one IA $w; fi; done
restore; say "ALL DONE, failures $F"
