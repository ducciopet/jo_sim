#!/bin/bash
# rep 1 of every paper-v2 final dataset; bags copied to bags/nested_tmp (container mount), analysed in the container, copy deleted.
cd ~/Desktop/jo_sim_sins; N=/mnt/nas-imperatore/datasets_SINS/derived/sins_final_v2; O=eval/analysis/nested/out; mkdir -p $O bags/nested_tmp
cp eval/analysis/nested/nested_boxes.py bags/nested_tmp/
for ds in coda_new coda lab kitti jrdb doals; do
  for d in $N/$ds/*_r1; do
    it=$(basename $d _r1); s=$d/selected.json; [ -f $s ] && grep -q rerun $s && d=${d}_rerun
    b=$(ls -d $d/S2*/ 2>/dev/null | grep -v _logs | head -1); [ -n "$b" ] || continue; b=${b%/}; n=$(basename $b)
    [ -f $O/${ds}__$it.json ] && continue
    rsync -a $b bags/nested_tmp/ && docker exec -u ros jo_sim_sins bash -c "source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash; cd /home/ros/bags/nested_tmp && nice -n 19 python3 nested_boxes.py $n out.json" && mv bags/nested_tmp/out.json $O/${ds}__$it.json
    rm -rf "bags/nested_tmp/${n:?}"
  done
done
echo NESTED DONE
