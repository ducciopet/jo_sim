#!/bin/bash
# 18/12 night recovery after the disk filled (LOQ - SINS): reduced bags -> NAS; reload mdetector image (laptop build, NAS
# tar, same ID as removed); redo mdetector F2 steady (truncated at 360 s by low disk), F3 moving/steady (empty);
# then LV-DOT F/F2/F3 (never started: no space for its input). Each finished output bag goes to the NAS (md5) + symlink.
cd /home/duccio/Desktop/jo_sim_sins; FL=bags/forelab_loq; O=$FL/ros1_out; L=$FL/chain_recover.log
N=/mnt/nas-imperatore/datasets_SINS/derived/forelab/runs_loq/ros1_out; DI=/mnt/nas-imperatore/datasets_SINS/docker_images
export DYNABLOX_LAT_MS=49.2
tonas() { local f=$1 a b; a=$(md5sum < $O/$f.bag | cut -d' ' -f1); timeout 1800 cp $O/$f.bag $N/$f.bag.tmp && b=$(timeout 1800 md5sum < $N/$f.bag.tmp | cut -d' ' -f1) && [ "$a" = "$b" ] && mv $N/$f.bag.tmp $N/$f.bag && echo "$a  $f.bag" >> $N/MD5SUMS.txt && cp -r $O/${f}_logs $N/ && rm -f -- "$O/${f:?}.bag" && ln -s $N/$f.bag $O/$f.bag && echo "$(date +%T) $f -> NAS" >> $L; }
bash eval/scripts/forelab/move_reduced_to_nas.sh >> $L 2>&1
for f in mdetectorF2_forelab_steady mdetectorF3_forelab_moving mdetectorF3_forelab_steady; do rm -rf -- "$O/${f:?}.bag" "$O/${f:?}_logs"; done
(cd $DI && timeout 1h md5sum -c mdetector-noetic__upstream.tar.gz.md5 && timeout 1h docker load -i mdetector-noetic__upstream.tar.gz) >> $L 2>&1
echo "mdetector image $(docker image inspect --format '{{.Id}}' mdetector-noetic:upstream 2>&1)" >> $L
for job in "mdetector steady F2" "mdetector moving F3" "mdetector steady F3" "lvdot moving F" "lvdot steady F" "lvdot moving F2" "lvdot steady F2" "lvdot moving F3" "lvdot steady F3"; do
  set -- $job; f=${1}${3}_forelab_$2
  echo "$(date '+%F %T') start $job df $(df -h / | tail -1 | awk '{print $4}')" >> $L
  bash eval/scripts/forelab/run_forelab_ros1.sh $1 $2 $3 >> $O/recover_$1.out 2>&1
  echo "$(date '+%F %T') end $job rc=$? size=$(stat -c %s $O/$f.bag 2>/dev/null) closed=$(grep -o "Closing.*" $O/${f}_logs/rec.log | head -1 | cut -c1-60)" >> $L
  [ $1 = mdetector ] && tonas $f
  [ $1 = mdetector ] && [ $2 = steady ] && [ $3 = F3 ] && rm -f -- $FL/ros1_in/mdetector_moving.bag $FL/ros1_in/mdetector_steady.bag
done
echo "$(date '+%F %T') RECOVER DONE df $(df -h / | tail -1 | awk '{print $4}')" >> $L
