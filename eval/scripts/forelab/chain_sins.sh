#!/bin/bash
# ForeLab SINS reps on the LOQ (18/12/2026), sequential (no other heavy job alongside, as the finals' quiet gate)
cd /home/duccio/Desktop/jo_sim_sins; L=bags/forelab_loq/chain_sins.log
for job in "steady S2" "moving S2r2" "steady S2r2" "moving S2r3" "steady S2r3"; do
  set -- $job; [ -e bags/forelab_loq/runs/${2}_forelab_$1 ] && { echo "skip $job" >> $L; continue; }
  echo "$(date '+%F %T') start $job load $(cut -d' ' -f1 /proc/loadavg)" >> $L
  docker exec -u ros jo_sim_sins bash /home/ros/bags/forelab_loq/run_forelab_sins.sh $1 $2 > /dev/null 2>&1
  echo "$(date '+%F %T') end $job rc=$? died=$(grep -l 'process has died' bags/forelab_loq/runs/${2}_forelab_$1_logs/*.log 2>/dev/null | wc -l)" >> $L
done
echo "$(date '+%F %T') ALL DONE" >> $L
