i=${I0:-0}; for a in ${ARMS:-A B AL BL B A BL AL}; do i=$((i+1)); bash /home/ros/bags/final_scratch/stereo_net/run_n.sh $a /home/ros/bags/final_scratch/stereo_net/r${i}_$a; done
