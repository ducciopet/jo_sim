#!/bin/bash
# After the ForeLab ROS1 chain (18/12, user OK "Fai quello che devi fare"): remove the three used ROS1 images (identical IDs
# to NAS docker_images/*__upstream.tar.gz, reloadable) and load unimt-noetic:upstream (Dell build, the image of the reported
# cross-domain ST runs) from the NAS, md5-checked. Disk: 20 GB free, unimt 20.6 GB.
L=/home/duccio/Desktop/jo_sim_sins/bags/forelab_loq/swap_images.log; N=/mnt/nas-imperatore/datasets_SINS/docker_images
until grep -q "ALL DONE" /home/duccio/Desktop/jo_sim_sins/bags/forelab_loq/chain_ros1.log 2>/dev/null; do sleep 60; done
echo "$(date '+%F %T') ros1 chain done; df $(df -h / | tail -1 | awk '{print $4}')" >> $L
docker rmi dynablox-noetic:upstream mdetector-noetic:upstream xu-rgbd-noetic:upstream >> $L 2>&1
echo "$(date '+%F %T') after rmi df $(df -h / | tail -1 | awk '{print $4}')" >> $L
cd $N && timeout 2h md5sum -c unimt-noetic__upstream__dell.tar.gz.md5 >> $L 2>&1 && timeout 3h docker load -i $N/unimt-noetic__upstream__dell.tar.gz >> $L 2>&1
docker image inspect --format '{{.Id}}' unimt-noetic:upstream >> $L 2>&1
echo "$(date '+%F %T') SWAP DONE df $(df -h / | tail -1 | awk '{print $4}')" >> $L
