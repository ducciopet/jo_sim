#!/bin/bash
# Stereo transport in COMPLETE runs (23/12, Alienware; user OK "Si" to 6 runs of 16_w1): D = Cyclone DDS default receive buffer, B = 4 MB
# (CYCLONEDDS_URI file), interleaved x3. Current paper-v2 binary and paper profile, not scored, sanity off (a dead run must not stop the chain).
cd /home/duccio/Desktop/jo_sim_sins; export NASROOT=/home/duccio/datasets_SINS DRY=0 NOSCORE=1 SANITY=0
N=$NASROOT/derived/sins_final/dev/stereobuf_aw/coda; mkdir -p $N; say() { echo "$(date '+%d/%m %T') $*"; }
udp() { awk '/^Udp: [0-9]/{print $6}' /proc/net/snmp; }
[ "$(git -C sins rev-parse --short HEAD)" = 220a266 ] || { say "precondition failed"; exit 1; }
trap 'powerprofilesctl set balanced' EXIT; powerprofilesctl set performance
for k in 1 2 3; do for a in D B; do U=""; [ $a = B ] && U="CYCLONEDDS_URI=file:///home/ros/bags/final_scratch/cdds_4mb.xml"
  u0=$(udp); ( while sleep 10; do echo "$(date +%T) RcvbufErrors $(udp) $(ss -uanm | grep -o 'rb[0-9]*' | sort | uniq -c | tr '\n' ' ')"; done > $N/net_${a}_r$k.log ) & S=$!
  PROF=${PROF:-coda_vjsye2i2pcar1lccbma_v2} TAG=$a REPS=$k NO=$N/$a RES=/tmp/unused_stereobuf CODA_RUN="$U STEREO=1 bash /home/ros/bags/replay/run_coda.sh" bash eval/scripts/final/run_final.sh coda 16_w1 > $N/chain_${a}_r$k.log 2>&1 || say "FAILED $a r$k"
  kill $S; L=$N/$a/16_w1_r$k; say "$a r$k RcvbufErrors $(( $(udp) - u0 )) camera-timing lines $(cat $L/*_logs/det.log | grep -c '\[stereo_camera\] camera timing')"; done; done; say "STEREOBUF DONE"
