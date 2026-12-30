#!/bin/bash
# Corrected copies of the 14 CODa windows with a front camera (user OK 30/12/2026, LOQ - SINS): new folder on the Kingston, originals untouched.
# Bag: coda_front_calib.py + message-by-message check; ground truth: coda_front_fov.py; stereo, odometry, gt.json: plain copies, checksum-verified.
cd "$(dirname "$0")/../../.." || exit 1
K=/media/duccio/KINGSTON/datasets_SINS; O=$K/derived/coda_windows; N=$K/derived/frontcal_root/derived/coda_windows; W="0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 11_w1 11_w2 11_w3 12_w1 12_w2 12_w3"
mkdir -p "$N"; Y=eval/results/dev/front_calib_29dec/front_calib.yaml; bad=0
D() { docker run --rm --name frontcal_prep -v "$K":/k -v "$PWD/eval":/e:ro --entrypoint bash jo-sim_sins:latest -c "source /opt/ros/jazzy/setup.bash; $1"; }
for w in $W; do
  if [ ! -e "$N/coda$w.checked" ]; then rm -rf "${N:?}/coda$w"
    D "python3 /e/datasets/coda_front_calib.py /k/derived/coda_windows/coda$w /k/derived/frontcal_root/derived/coda_windows/coda$w /e/results/dev/front_calib_29dec/front_calib.yaml && python3 /e/datasets/coda_front_calib_check.py /k/derived/coda_windows/coda$w /k/derived/frontcal_root/derived/coda_windows/coda$w" 2>&1 | grep -v INFO
    [ "${PIPESTATUS[0]}" = 0 ] && touch "$N/coda$w.checked" || { echo "FAIL $w"; bad=1; }; fi
  for f in coda${w}_stereo coda${w}_odom coda${w}_gt.json; do rsync -r "$O/$f" "$N/"; [ -z "$(rsync -rnc --out-format=%n "$O/$f" "$N/")" ] || { echo "COPY FAIL $f"; bad=1; }; done
done
D "pip install -q --user --break-system-packages pandas; python3 /e/datasets/coda_front_fov.py /k/derived/coda_windows /e/results/dev/front_calib_29dec/front_calib.yaml /k/derived/frontcal_root/derived/coda_windows $W" 2>&1 | grep -v INFO || bad=1
echo "PREPARE END bad=$bad"
