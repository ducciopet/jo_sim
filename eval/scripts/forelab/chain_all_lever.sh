#!/bin/bash
# ForeLab full rerun with the lever-arm odometry (18/12, LOQ - SINS). Disk-aware, strictly sequential:
#  A reduced bags NAS -> local (SINS container cannot see the NAS)   B SINS S2/S2r2/S2r3 x moving/steady
#  C local reduced bags -> NAS symlinks again                         D per ROS1 method: load image (NAS tar, md5), 6 runs, rmi
#  (lvdot image kept on disk, run last). M-detector bags -> NAS after each run (1.5-2.3 GB each).
R=/home/duccio/Desktop/jo_sim_sins; cd $R; FL=bags/forelab_loq; L=$FL/chain_all.log; O=$FL/ros1_out; mkdir -p $O $FL/runs
NR=/mnt/nas-imperatore/datasets_SINS/derived/forelab/reduced_loq; NO=/mnt/nas-imperatore/datasets_SINS/derived/forelab/runs_loq/ros1_out
DI=/mnt/nas-imperatore/datasets_SINS/docker_images; export DYNABLOX_LAT_MS=49.2
log() { echo "$(date '+%F %T') $* | df $(df -h / | tail -1 | awk '{print $4}')" >> $L; }
tonas() { local f=$1 a b; a=$(md5sum < $O/$f.bag | cut -d' ' -f1); timeout 1800 cp $O/$f.bag $NO/$f.bag.tmp && b=$(timeout 1800 md5sum < $NO/$f.bag.tmp | cut -d' ' -f1) && [ "$a" = "$b" ] && mv $NO/$f.bag.tmp $NO/$f.bag && echo "$a  $f.bag" >> $NO/MD5SUMS.txt && cp -r $O/${f}_logs $NO/ && rm -f -- "$O/${f:?}.bag" && ln -s $NO/$f.bag $O/$f.bag && log "$f -> NAS"; }
log "A start"
for s in moving steady; do
  [ -L $FL/forelab_$s ] || continue
  mkdir -p $FL/forelab_$s.local && timeout 2h cp $NR/forelab_$s/* $FL/forelab_$s.local/ && (cd $FL/forelab_$s.local && md5sum *.mcap | sed "s#  #  forelab_$s/#") > $FL/md5_$s.txt
  if diff <(grep "forelab_$s/.*mcap" $NR/MD5SUMS.txt) $FL/md5_$s.txt > /dev/null; then rm -f $FL/forelab_$s && mv $FL/forelab_$s.local $FL/forelab_$s && log "local $s md5 OK"; else log "MD5 MISMATCH $s: stop"; exit 1; fi
done
for job in "moving S2" "steady S2" "moving S2r2" "steady S2r2" "moving S2r3" "steady S2r3"; do
  set -- $job; log "start SINS $job"
  docker exec -u ros jo_sim_sins bash /home/ros/bags/forelab_loq/run_forelab_sins.sh $1 $2 > /dev/null 2>&1
  log "end SINS $job rc=$? died=$(grep -l 'process has died' $FL/runs/${2}_forelab_$1_logs/*.log 2>/dev/null | wc -l)"
done
for s in moving steady; do rm -rf -- "$FL/forelab_${s:?}" && ln -s $NR/forelab_$s $FL/forelab_$s; done; log "C reduced bags back to NAS symlinks"
for m in dynablox mdetector xu lvdot; do
  img=$m-noetic; [ $m = xu ] && img=xu-rgbd-noetic
  if [ $m != lvdot ]; then (cd $DI && timeout 1h md5sum -c ${img}__upstream.tar.gz.md5 && timeout 1h docker load -i ${img}__upstream.tar.gz) >> $L 2>&1; fi
  log "image $img:upstream $(docker image inspect --format '{{.Id}}' $img:upstream 2>&1)"
  for rep in F F2 F3; do for s in moving steady; do
    f=${m}${rep}_forelab_$s; log "start $f"
    bash eval/scripts/forelab/run_forelab_ros1.sh $m $s $rep >> $O/chain_$m.out 2>&1
    log "end $f rc=$? size=$(stat -c %s $O/$f.bag 2>/dev/null) rec_closed_at=$(grep -o 'Closing.*' $O/${f}_logs/rec.log | grep -o ', [0-9.]*\]' | head -1)"
    [ $m = mdetector ] && tonas $f
  done; done
  rm -f -- $FL/ros1_in/${m:?}_moving.bag $FL/ros1_in/${m:?}_steady.bag
  [ $m != lvdot ] && docker rmi $img:upstream >> $L 2>&1
done
log "ALL DONE"
