#!/usr/bin/env python3
"""Post-run sanity check (4/12/2026, after the Dell A/B of 3/12 ran 81 SINS runs with YOLO dead: python 'lap' missing in the
image, ultralytics raised on every frame and nobody noticed). Called by run_final.sh after every run, before scoring; a
failure stops the chain, so a broken environment costs one run, not a night.

Checks (exit 1 with the reasons on stdout if any FAILS; warnings only print):
  1. det.log has no Python exception from a SINS node: 'Traceback', 'Error in inference', 'ModuleNotFoundError',
     'No module named', 'ImportError', '[ERROR]' (the shutdown tracebacks of the replay helpers in adapter.log/stereo.log
     are not checked: they are the normal SIGINT exit). 08/12: the tf2_buffer line "Do not call canTransform or lookupTransform
     with a timeout unless you are using another thread" is not counted as [ERROR]: it is in every paper-v2 lab final (5 per run,
     S2 1942/1945/1947 r1 checked), a ROS warning logged at ERROR level, not a failure
  2. the run bag has the SINS outputs: fused detections and tracks with >= 90% of the scans of the busiest of them
  3. YOLO alive (unless --no-yolo, for LiDAR-only arms): every /yolo_seg_track/*/detections topic in the bag has
     >= 50% as many messages as the fused detections, and at least one camera topic exists
  3b. stereo camera alive (22/12/2026, found after 3 of the 90 paper-v2 CODa finals had run without it and passed): when the
     stereo camera is configured (det.log has '[stereo_camera] depth (aligned'), its cloud must have reached the detector, i.e.
     det.log has a '[stereo_camera] camera timing' line or non-zero 'stereo_camera_yolo: pts='. Both missing = the cloud
     never arrived. One signal alone is not a failure (PS2 10_w4_r1 lacks the timing line, its leaves are there)
  4. warning: no non-zero 'front_camera_yolo ... boxes=' / '*_yolo: ... boxes=' line in det.log (a window can have no
     person in view, so this is not a failure)
  5. warning: feature switches that should log activity: prints the last 'fused leaves:' and 'shape memory:' lines
usage: run_sanity.py <run bag dir> <logs dir> [--no-yolo]
"""
import re, sys
from pathlib import Path

def counts(meta):
    txt = Path(meta).read_text(); out = {}
    for m in re.finditer(r'name:\s*(\S+)[\s\S]*?message_count:\s*(\d+)', txt):
        out.setdefault(m.group(1), int(m.group(2)))
    return out

def main():
    a = [x for x in sys.argv[1:] if not x.startswith('--')]
    no_yolo = '--no-yolo' in sys.argv
    run, logs = Path(a[0]), Path(a[1])
    fail, warn = [], []
    det = logs / 'det.log'
    if not det.exists(): fail.append('det.log missing')
    else:
        txt = det.read_text(errors='replace')
        txt = '\n'.join(l for l in txt.splitlines() if 'Do not call canTransform or lookupTransform with a timeout' not in l)
        for pat in ('Traceback', 'Error in inference', 'ModuleNotFoundError', 'No module named', 'ImportError', '[ERROR]'):
            n = txt.count(pat)
            if n: fail.append(f'det.log: {n} x "{pat}"; first: ' + txt[txt.index(pat):txt.index(pat) + 160].replace('\n', ' | '))
        boxes = [float(x) for x in re.findall(r'_yolo: pts=[0-9.]+ clusters=[0-9.]+ boxes=([0-9.]+)', txt)]
        if not no_yolo and boxes and max(boxes) == 0: warn.append(f'YOLO leaf boxes are 0 in all {len(boxes)} detector lines')
        if '[stereo_camera] depth (aligned' in txt and '[stereo_camera] camera timing' not in txt \
                and not any(float(x) > 0 for x in re.findall(r'stereo_camera_yolo: pts=([0-9.]+)', txt)):
            fail.append('stereo camera dead: its cloud never reached the detector (no camera timing line, no leaf points)')
        for key in ('fused leaves:', 'shape memory:'):
            ls = [l for l in txt.splitlines() if key in l]
            if ls: warn.append('last ' + ls[-1][ls[-1].index(key):][:220])
    meta = run / 'metadata.yaml'
    if not meta.exists(): fail.append('metadata.yaml missing (bag not closed?)')
    else:
        c = counts(meta)
        fused = c.get('/sins/dbscan_detector/fused/detections3d', 0); trk = c.get('/sins/tracker/tracks', 0)
        ref = max(fused, trk, 1)
        if fused < 0.9 * ref or trk < 0.9 * ref or ref < 10: fail.append(f'SINS outputs short: fused {fused}, tracks {trk}')
        yolo = {k: v for k, v in c.items() if k.startswith('/yolo_seg_track/') and k.endswith('/detections')}
        if not no_yolo:
            if not yolo: fail.append('no YOLO detections topic in the bag')
            for k, v in yolo.items():
                if v < 0.5 * fused: fail.append(f'YOLO topic {k}: {v} messages for {fused} scans')
    for w in warn: print('WARN', w)
    for f in fail: print('FAIL', f)
    print('SANITY', 'FAILED' if fail else 'OK', run.name)
    sys.exit(1 if fail else 0)

if __name__ == '__main__':
    main()
