#!/bin/bash
# ForeLab rerun with the CORRECTED extrinsics (calib_18dec.md, extrinsics_forelab.json), LOQ, one job at a time (real time).
# User OK 18/12 (rerun with the correct values, run at night). Steps, logged to bags/forelab_loq/chain_calib.log:
#  1 per sequence: robot bag with corrected /tf_static (rewrite_tf_static.py, NAS -> local), SINS S2/S2r2/S2r3 (unchanged
#    harness), then bag -> NAS reduced_loq_calib (md5) and forelab_<seq> -> symlink to it (all later readers see the fix)
#  2 LV-DOT F/F2/F3 (FORELAB_CALIB=1: *_forelab_calib.yaml), rmi lvdot (reloadable, NAS tar)
#  3 Xu F/F2/F3 and Xu+YOLO F/F2/F3 (calib yaml), rmi xu
#  4 UniMT image; CP(CODa)+ST (manifests use the corrected tf_static); UniMT a/b/c (infer_jo_forelab.py corrected);
#    EMMC / DFM (SINS S2 YOLO boxes, corrected camera); EagerMOT a/b/c
#  5 scoring: GT prepared_calib (in_fov with the corrected camera), views e3 / state / pdprev, Dynablox and M-detector
#    re-scored on their existing runs (LiDAR + odometry only: lidaronly_stale/) -> eval/results/forelab/coda_eval_calib,
#    res_forelab_calib.json
# Old (stale-tf) outputs: NAS derived/forelab/runs_loq/stale_tf_18dec. Start: see eval/COORDINATION.md.
set -u
R=/home/duccio/Desktop/jo_sim_sins; cd $R; FL=$R/bags/forelab_loq; L=$FL/chain_calib.log; X=$R/eval/scripts/forelab
# SINS_DATA = datasets_SINS root: the NAS in the lab, or the Kingston copy (same layout) when the lab is closed (18/12)
SD=${SINS_DATA:-/mnt/nas-imperatore/datasets_SINS}; NB=$SD/derived/forelab; NR=$NB/reduced_loq; NC=$NB/reduced_loq_calib; DI=$SD/docker_images
log() { echo "$(date '+%F %T') $* | df $(df -h --output=avail / | tail -1 | tr -d ' ')" >> $L; }
need() { local f; f=$(df --output=avail -BG / | tail -1 | tr -dc 0-9); [ "$f" -ge "$1" ] || { log "DISK LOW ($f G < $1 G) before $2: STOP"; exit 1; }; }
load() { (cd $DI && timeout 1h md5sum -c $1__upstream.tar.gz.md5 && timeout 1h docker load -i $1__upstream.tar.gz) >> $L 2>&1 || { log "LOAD $1 FAILED: STOP"; exit 1; }; log "image $1 $(docker image inspect -f '{{.Id}}' $1:upstream)"; }
log "=== chain_calib_night start, data root $SD"
timeout 60 mkdir -p $NC && [ -e $NR/forelab_moving/metadata.yaml ] || { log "data root not reachable: STOP"; exit 1; }
# Dynablox / M-detector (re-scored only): Dynablox runs local copy (md5 vs NAS stale_tf_18dec), M-detector runs on the data root
LO=$FL/lidaronly; mkdir -p $LO; ln -sf $FL/lidaronly_local/dynablox*.bag $LO/; ln -sf $NB/runs_loq/ros1_out/mdetector*.bag $LO/
[ $(ls -L $LO/*.bag 2>/dev/null | wc -l) = 12 ] || log "WARNING: lidaronly runs found $(ls -L $LO/*.bag 2>/dev/null | wc -l) / 12"
mkdir -p $FL/runs $FL/ros1_out
# 1 ---------------------------------------------------------------------------------------------------------------------
for s in moving steady; do
  if [ ! -e $NC/forelab_$s/metadata.yaml ]; then
    need 18 "bag $s"; rm -rf -- "$FL/forelab_$s.calib"
    timeout 2h python3 $X/calib/rewrite_tf_static.py $NR/forelab_$s $FL/forelab_$s.calib >> $L 2>&1 || { log "REWRITE $s FAILED: STOP"; exit 1; }
    rm -f -- "$FL/forelab_$s"; mv $FL/forelab_$s.calib $FL/forelab_$s; log "local corrected bag $s"
  else rm -f -- "$FL/forelab_$s"; mkdir -p $FL/forelab_$s && timeout 2h cp $NC/forelab_$s/* $FL/forelab_$s/ && log "local copy of NAS corrected bag $s"; fi
  for t in S2 S2r2 S2r3; do
    [ -e $FL/runs/${t}_forelab_$s ] && { log "skip SINS $s $t (exists)"; continue; }
    log "start SINS $s $t"
    docker exec -u ros jo_sim_sins bash /home/ros/bags/forelab_loq/run_forelab_sins.sh $s $t > /dev/null 2>&1
    log "end SINS $s $t rc=$? died=$(grep -l 'process has died' $FL/runs/${t}_forelab_${s}_logs/*.log 2>/dev/null | wc -l)"
  done
  if [ ! -e $NC/forelab_$s/metadata.yaml ]; then
    timeout 60 mkdir -p $NC/forelab_$s.tmp && timeout 2h cp $FL/forelab_$s/* $NC/forelab_$s.tmp/ \
      && diff <(cd $FL/forelab_$s && md5sum *) <(cd $NC/forelab_$s.tmp && timeout 1h md5sum *) > /dev/null \
      && (cd $FL/forelab_$s && md5sum *) > $NC/forelab_$s.tmp/MD5SUMS.txt && mv $NC/forelab_$s.tmp $NC/forelab_$s \
      || { log "NAS COPY $s FAILED (local bag kept): STOP"; exit 1; }
    log "corrected bag $s -> NAS (md5 OK)"
  fi
  rm -rf -- "$FL/forelab_${s:?}"; ln -s $NC/forelab_$s $FL/forelab_$s
done
# 2-3 -------------------------------------------------------------------------------------------------------------------
export FORELAB_CALIB=1
for m in lvdot xu; do
  [ $m = xu ] && { need 14 "load xu"; load xu-rgbd-noetic; }
  for rep in F F2 F3; do for s in moving steady; do
    f=${m}${rep}_forelab_$s; need 8 $f; log "start $f"
    bash $X/run_forelab_ros1.sh $m $s $rep >> $FL/ros1_out/chain_calib_$m.out 2>&1
    log "end $f rc=$? size=$(stat -c %s $FL/ros1_out/$f.bag 2>/dev/null)"
  done; done
  rm -f -- $FL/ros1_in/${m:?}_moving.bag $FL/ros1_in/${m:?}_steady.bag
  if [ $m = xu ]; then for s in moving steady; do bash $X/run_forelab_xuyolo.sh $s >> $L 2>&1; log "xuyolo $s rc=$?"; done; fi
  docker rmi ${m/xu/xu-rgbd}-noetic:upstream >> $L 2>&1 && log "rmi $m (reloadable from NAS tar)"
done
# 4 ---------------------------------------------------------------------------------------------------------------------
need 30 "load unimt"; load unimt-noetic
C=$FL/cross; XC=$X/cross; mkdir -p $C/out
for s in moving steady; do
  need 6 "ST $s"
  nice -n 10 python3 $XC/make_manifest_cross.py $FL/forelab_$s $FL/odom_forelab_$s $C forelab_$s > $C/out/forelab_$s.export.log 2>&1 || { log "ST EXPORT FAILED $s"; continue; }
  docker run --rm --gpus all --name xd_st_forelab -v $C:$C -v $R/eval/baselines/unimt:/jo:ro unimt-noetic:upstream \
    bash -c "cd /ws && python3.10 -u /jo/infer_coda.py $C/forelab_$s.npz $C/out/${s}_tracks.csv $C/out/${s}_dets.csv" > $C/out/$s.log 2>&1
  log "ST $s rc=$? $(tail -1 $C/out/$s.log | cut -c1-150)"; rm -rf -- "$C/forelab_${s:?}"
done
for s in moving steady; do for r in a b c; do
  need 6 "unimt $r $s"; log "start unimt$r $s"
  bash $X/run_forelab_unimt.sh $s $r > $FL/ros1_out/unimt${r}_forelab_${s}_run.log 2>&1; log "end unimt$r $s rc=$? $(tail -1 $FL/ros1_out/unimt${r}_forelab_${s}_run.log)"
done; rm -f -- "$FL/ros1_in/unimt_${s:?}.bag"; done
mkdir -p $C/em/EMMC $C/em/DFM
for s in moving steady; do
  python3 $XC/export_cross_2d.py forelab $s $C/em/in_$s.json > $C/em/export_$s.log 2>&1 || { log "EXPORT2D FAILED $s: $(tail -1 $C/em/export_$s.log)"; continue; }
  for m in EMMC DFM; do
    case $m in EMMC) run=eagermot/run_eagermot_coda_mc.py;; DFM) run=deepfusionmot/run_deepfusionmot_coda.py;; esac
    docker run --rm -v $C:$C baselines-em:sins_em python $run $C/em/in_$s.json $C/em/$m/$s.runner.csv > $C/em/$m/$s.log 2>&1 \
      && python3 $XC/snap_stamps.py $C/em/in_$s.json $C/em/$m/$s.runner.csv $C/em/$m/$s.csv >> $C/em/$m/$s.log 2>&1
    log "$m $s rc=$? $(tail -1 $C/em/$m/$s.log | cut -c1-150)"
  done
done
E=$FL/eagermot_out; mkdir -p $E
for s in moving steady; do for r in a b c; do
  python3 eval/baselines/eagermot/export_inputs_forelab.py $s $r > $E/export_${r}_$s.log 2>&1 || { log "EAGERMOT EXPORT FAILED $r $s"; continue; }
  docker run --rm -v $E:$E baselines-em:sins_em python eagermot/run_eagermot_jo.py $E/in_${r}_$s.json $E/eagermot${r}_$s.csv > $E/eagermot${r}_$s.log 2>&1
  log "eagermot $r $s rc=$? $(tail -1 $E/eagermot${r}_$s.log | cut -c1-150)"
done; done
# 5 ---------------------------------------------------------------------------------------------------------------------
log "scoring"
GTDIR=prepared_calib EVOUT=$FL/eval/calib XUYOLO=1 PDPREV=1 TRACKERS=1 LIDARONLY_DIR=$FL/lidaronly bash $X/forelab_e3_eval.sh >> $L 2>&1
mkdir -p eval/results/forelab/coda_eval_calib && cp -r $FL/eval/calib/{e3,state,pdprev,cmds.txt} eval/results/forelab/coda_eval_calib/
FORELAB_EVAL=eval/results/forelab/coda_eval_calib FORELAB_RES=eval/results/forelab/res_forelab_calib.json FORELAB_EXTRA=1 \
  python3 $X/forelab_e3_table.py >> $L 2>&1; log "table rc=$?"
log "=== CALIB ALL DONE (UniMT rows: bag -> CSV scoring still to add)"
