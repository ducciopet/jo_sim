#!/bin/bash
# 18/12 user: "La avvii stanotte, ti lascio connesso all'hard disk". Waits for the Kingston copy of datasets_SINS (same layout
# as the NAS) to be mounted, and for no coda_eval job to be running (CPU load would disturb the real-time runs), then starts
# chain_calib_night.sh with SINS_DATA on that disk. Log: bags/forelab_loq/start_when_disk.log
R=/home/duccio/Desktop/jo_sim_sins; L=$R/bags/forelab_loq/start_when_disk.log
echo "$(date '+%F %T') waiting for the disk" >> $L
while :; do
  for f in /media/*/*/datasets_SINS/derived/forelab/reduced_loq/forelab_moving/metadata.yaml /media/*/datasets_SINS/derived/forelab/reduced_loq/forelab_moving/metadata.yaml /run/media/*/*/datasets_SINS/derived/forelab/reduced_loq/forelab_moving/metadata.yaml /mnt/*/datasets_SINS/derived/forelab/reduced_loq/forelab_moving/metadata.yaml; do
    [ -e "$f" ] || continue; case "$f" in /mnt/nas-imperatore/*) continue;; esac
    D=${f%/derived/forelab/*}
    if pgrep -f "[c]oda_eval.py" > /dev/null; then sleep 60; continue 2; fi
    docker ps --format '{{.Names}}' | grep -qx jo_sim_sins || { echo "$(date '+%F %T') container jo_sim_sins not running: STOP" >> $L; exit 1; }
    echo "$(date '+%F %T') disk found: $D -> start chain_calib_night.sh" >> $L
    SINS_DATA=$D exec $R/eval/scripts/forelab/chain_calib_night.sh
  done
  sleep 60
done
