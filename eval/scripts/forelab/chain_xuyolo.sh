#!/bin/bash
set -e
DI=/mnt/nas-imperatore/datasets_SINS/docker_images
cd $DI && timeout 1h md5sum -c xu-rgbd-noetic__upstream.tar.gz.md5 && timeout 1h docker load -i xu-rgbd-noetic__upstream.tar.gz
echo "image $(docker image inspect -f '{{.Id}}' xu-rgbd-noetic:upstream)"
S=/home/duccio/Desktop/jo_sim_sins/eval/scripts/forelab/run_forelab_xuyolo.sh
$S moving; $S steady
echo "XUYOLO ALL DONE"
