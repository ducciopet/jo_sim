#!/usr/bin/env python3
"""Detections of one YOLO segmentation model on the extracted dev images, as the SINS node calls it (1280 px, 16 bit, no tracker), kept from confidence 0.15 (29/12). COCO models: the movable classes of the profile; yoloe-*: the same given as text, plus "kick scooter".
usage (sins image, GPU, no network): yolo_models_run.py <weights> <image dir> <out csv.gz>      time = whole predict() call, median after 20 images"""
import sys, time, glob, os, csv, gzip, numpy as np, torch, cv2
from ultralytics import YOLO, YOLOE
W, I, OUT = sys.argv[1:4]; F = sorted(glob.glob(f'{I}/*.png')); NAMES = ['person', 'bicycle', 'car', 'motorcycle', 'bus', 'truck', 'dog', 'cat', 'horse']; text = 'yoloe' in W
if text: m = YOLOE(W); N = NAMES + ['kick scooter']; m.set_classes(N, m.get_text_pe(N)); kw = {}
else: m = YOLO(W); kw = dict(classes=[k for k, v in m.names.items() if v in NAMES])
ms = []; n = 0
with gzip.open(OUT, 'wt') as f:
    o = csv.writer(f); o.writerow('image cls conf x0 y0 x1 y1'.split())
    for k, p in enumerate(F):
        a = cv2.imread(p); torch.cuda.synchronize(); t = time.perf_counter(); r = m.predict(a, conf=.15, imgsz=1280, device='cuda', quantize=16, verbose=False, **kw)[0]; torch.cuda.synchronize(); ms.append(1e3 * (time.perf_counter() - t)); b = r.boxes
        for c, s, x in zip(b.cls.int().tolist(), b.conf.tolist(), b.xyxy.tolist()): o.writerow([os.path.basename(p)[:-4], r.names[c], round(s, 3), *[round(v, 1) for v in x]]); n += 1
print(f'{os.path.basename(W)}: {len(F)} images, {n} boxes, ms median {np.median(ms[20:]):.1f} p90 {np.percentile(ms[20:], 90):.1f}, GPU memory {torch.cuda.max_memory_reserved() / 1e6:.0f} MB, classes {r.names if text else "COCO"}')
