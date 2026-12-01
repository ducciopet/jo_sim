#!/bin/bash
# Save the Docker images of SINS and of the comparison methods to the NAS, ready to `docker load` on any PC (user 1/12).
# Waits for the laptop latency chain to finish (never runs during a latency measurement). gzip via pigz, md5 per file.
# Restore:  pigz -dc <name>.tar.gz | docker load     (or: docker load -i <name>.tar.gz)
set -u
D=/mnt/nas-imperatore/datasets_SINS/docker_images
WAIT_LOG=${WAIT_LOG:-}
if [ -n "$WAIT_LOG" ]; then until grep -q "ALL DONE" "$WAIT_LOG" 2>/dev/null; do sleep 60; done; fi
mkdir -p "$D"
for img in unimt-noetic:upstream dynablox-noetic:upstream mdetector-noetic:upstream lvdot-noetic:upstream xu-rgbd-noetic:upstream jo-sim_sins:latest; do
  f="$D/${img/:/__}.tar.gz"
  [ -e "$f.md5" ] && { echo "skip $img (already saved)"; continue; }
  echo "$(date +%T) saving $img"
  id=$(docker image inspect -f '{{.Id}}' "$img") || { echo "MISSING $img"; continue; }
  if docker save "$img" | pigz -p 6 > "$f.part" && mv "$f.part" "$f"; then
    (cd "$D" && md5sum "$(basename "$f")" > "$(basename "$f").md5")
    echo "$img $id $(du -h "$f" | cut -f1) $(date +%F)" >> "$D/INDEX.txt"
    echo "$(date +%T) saved $img"
  else echo "FAILED $img"; rm -f "$f.part"; fi
done
cat > "$D/README.md" <<'R'
# Docker images for SINS and the comparison methods (saved from the user's laptop, 1/12/2026)
Restore on any PC:  `docker load -i <name>.tar.gz`  (check first: `md5sum -c <name>.tar.gz.md5`)
- unimt-noetic:upstream   CenterPoint CODa / UniMT / SimpleTrack (Dockerfile: jo_sim eval/baselines/unimt/Dockerfile; weights NOT inside: NAS derived/baselines_ckpts/unimt/centerpoint_coda.pth, md5 cce1f9c6c4b14eacbdcb87e1c2242b54, mounted at run time)
- *__dell.tar.gz + INDEX_dell.txt: images saved from the Dell (incl. the kitti/doals variants used in the reported runs; EMMC/DFM/EagerMOT env)
- dynablox-noetic, mdetector-noetic, lvdot-noetic, xu-rgbd-noetic: upstream code as reproduced (Dockerfiles in jo_sim eval/baselines/<method>/)
- jo-sim_sins:latest      the SINS container (ROS 2 Jazzy; SINS paper-v2 build inside /home/ros/local_install)
INDEX.txt lists image id, size and date.
R
echo "$(date +%T) ALL SAVED"
