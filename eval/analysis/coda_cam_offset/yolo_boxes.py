#!/usr/bin/env python3
"""Container side of offset_measure.py: YOLO (weights/yolo26s.pt, COCO) person / vehicle boxes for every JPEG of each
<win>_<cam> folder -> yolo.json {stamp: [[x0, y0, x1, y1, 'per'|'veh', conf], ...]}. usage: yolo_boxes.py <out dir>"""
import sys, json
from pathlib import Path
from ultralytics import YOLO
m = YOLO('/home/ros/src/sins/weights/yolo26s.pt'); G = {0: 'per', 2: 'veh', 5: 'veh', 7: 'veh'}
for D in sorted(Path(sys.argv[1]).glob('*_*')):
    if not (D / 'meta.json').exists() or (D / 'yolo.json').exists(): continue
    out = {}
    for f in sorted(D.glob('*.jpg')):
        r = m.predict(str(f), conf=0.3, classes=list(G), verbose=False, half=True)[0]
        out[f.stem] = [[*map(float, b.xyxy[0].tolist()), G[int(b.cls)], float(b.conf)] for b in r.boxes]
    json.dump(out, open(D / 'yolo.json', 'w')); print(D.name, len(out), flush=True)
