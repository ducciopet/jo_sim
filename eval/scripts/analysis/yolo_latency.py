#!/usr/bin/env python3
"""YOLO 2D time per image on the laptop (1/12): the same model call as SINS's yolo_seg_track_detector and as the
offline 2D boxes given to EMMC / EagerMOT / DeepFusionMOT (yolo26s-seg.pt, imgsz 1280, fp16, ByteTrack persist).
CUDA-synchronised time of model.track() per image, images preloaded in RAM (no file I/O timed), first 20 skipped.
usage: yolo_latency.py <weights> <image dir> <out json>"""
import glob, json, sys, time
import cv2, numpy as np, torch
from ultralytics import YOLO
w, d, out = sys.argv[1:4]
m = YOLO(w)
imgs = [cv2.imread(f) for f in sorted(glob.glob(d + '/*.png'))]
t = []
for im in imgs:
    torch.cuda.synchronize(); t0 = time.perf_counter()
    m.track(im, imgsz=1280, half=True, persist=True, verbose=False, tracker='bytetrack.yaml')
    torch.cuda.synchronize(); t.append((time.perf_counter() - t0) * 1e3)
a = np.array(t[20:])
r = dict(n=len(a), image_shape=list(imgs[0].shape), median=round(float(np.median(a)), 1), p90=round(float(np.percentile(a, 90)), 1), max=round(float(a.max()), 1))
print(r); json.dump(r, open(out, 'w'))
