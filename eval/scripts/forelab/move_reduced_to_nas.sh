#!/bin/bash
# 18/12 night: LOQ disk full (8 GB). Move the reduced ForeLab bags (made by forelab_reduce.py, mine) to the NAS with md5
# verification, leave a symlink; the remaining converters read them from the NAS.
cd /home/duccio/Desktop/jo_sim_sins/bags/forelab_loq; N=/mnt/nas-imperatore/datasets_SINS/derived/forelab/reduced_loq
timeout 30 mkdir -p $N
for s in moving steady; do
  d=forelab_$s; [ -L $d ] && continue; timeout 60 mkdir -p $N/$d; ok=1
  for f in $d/*; do a=$(md5sum < $f | cut -d' ' -f1); timeout 3h cp $f $N/$f.tmp && b=$(timeout 2h md5sum < $N/$f.tmp | cut -d' ' -f1) && [ "$a" = "$b" ] && mv $N/$f.tmp $N/$f && echo "$a  $f" >> $N/MD5SUMS.txt || ok=0; done
  [ $ok = 1 ] && rm -rf -- "${d:?}" && ln -s $N/$d $d && echo "$(date +%T) moved $d"
done
df -h / | tail -1
