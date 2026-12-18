#!/bin/bash
# ForeLab learned trackers on the LOQ (18/12/2026), after the Xu+YOLO chain (disk): load unimt-noetic:upstream (NAS tar, md5),
#  ST   = CenterPoint (CODa weights) + SimpleTrack: make_manifest_cross.py + UNCHANGED infer_coda.py, as the crossdomain lab runs
#  UniMT= CMDT + SimpleTrack, run_forelab_unimt.sh, reps a b c (records /unimt/detections too, EagerMOT's input)
#  EMMC / DFM = crossdomain runners in baselines-em:sins_em on the ST detections + SINS S2 YOLO boxes (export_cross_2d.py forelab)
set -u
R=/home/duccio/Desktop/jo_sim_sins; cd $R; FL=$R/bags/forelab_loq; L=$FL/cross; X=$R/eval/scripts/forelab/cross
log() { echo "$(date '+%F %T') $* | df $(df -h --output=avail / | tail -1 | tr -d ' ')"; }
until grep -q "XUYOLO ALL DONE" $FL/chain_xuyolo.log; do sleep 30; done; log "xuyolo done"
docker rmi xu-rgbd-noetic:upstream >/dev/null && log "rmi xu-rgbd (reloadable from NAS tar)"
DI=/mnt/nas-imperatore/datasets_SINS/docker_images
(cd $DI && timeout 1h md5sum -c unimt-noetic__upstream.tar.gz.md5 && timeout 1h docker load -i unimt-noetic__upstream.tar.gz) || { log "UNIMT LOAD FAILED"; exit 1; }
log "image $(docker image inspect -f '{{.Id}}' unimt-noetic:upstream)"
mkdir -p $L/out
for s in moving steady; do
  [ -e $L/forelab_$s.npz ] || nice -n 10 python3 $X/make_manifest_cross.py $FL/forelab_$s $FL/odom_forelab_$s $L forelab_$s > $L/out/forelab_$s.export.log 2>&1 || { log "EXPORT FAILED $s"; continue; }
  docker run --rm --gpus all --name xd_st_forelab -v $L:$L -v $R/eval/baselines/unimt:/jo:ro unimt-noetic:upstream \
    bash -c "cd /ws && python3.10 -u /jo/infer_coda.py $L/forelab_$s.npz $L/out/${s}_tracks.csv $L/out/${s}_dets.csv" > $L/out/$s.log 2>&1
  log "ST $s rc=$? last=$(tail -1 $L/out/$s.log) scans_out=$(tail -n +2 $L/out/${s}_tracks.csv | cut -d, -f1 | sort -u | wc -l)"
  rm -rf -- "$L/forelab_${s:?}"
done
for s in moving steady; do for r in a b c; do
  log "start unimt$r $s"; eval/scripts/forelab/run_forelab_unimt.sh $s $r > $FL/ros1_out/unimt${r}_forelab_${s}_run.log 2>&1; log "end unimt$r $s rc=$? $(tail -1 $FL/ros1_out/unimt${r}_forelab_${s}_run.log)"
done; rm -f -- "$FL/ros1_in/unimt_${s:?}.bag"; done
mkdir -p $L/em/EMMC $L/em/DFM
for s in moving steady; do
  python3 $X/export_cross_2d.py forelab $s $L/em/in_$s.json > $L/em/export_$s.log 2>&1 || { log "EXPORT2D FAILED $s: $(tail -1 $L/em/export_$s.log)"; continue; }
  log "export2d $s: $(tail -1 $L/em/export_$s.log | cut -c1-200)"
  for m in EMMC DFM; do
    case $m in EMMC) run=eagermot/run_eagermot_coda_mc.py;; DFM) run=deepfusionmot/run_deepfusionmot_coda.py;; esac
    docker run --rm -v $L:$L baselines-em:sins_em python $run $L/em/in_$s.json $L/em/$m/$s.runner.csv > $L/em/$m/$s.log 2>&1 \
      && python3 $X/snap_stamps.py $L/em/in_$s.json $L/em/$m/$s.runner.csv $L/em/$m/$s.csv >> $L/em/$m/$s.log 2>&1
    log "$m $s rc=$? $(tail -1 $L/em/$m/$s.log | cut -c1-200)"
  done
done
log "TRACKERS ALL DONE"
