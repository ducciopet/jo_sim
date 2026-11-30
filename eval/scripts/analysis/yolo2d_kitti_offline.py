#!/usr/bin/env python3
"""YOLO 2D boxes on the 21 KITTI tracking seqs, offline (30/11, user OK; for the Dell's EMMC/DFM cross-domain KITTI runs).
Same model call as sins/scripts/yolo_seg_track_detector.py infer_and_annotate() with the kitti_tracking_v2 profile
(sins/cfg/kitti_tracking_v2/detection.yaml): yolo26s-seg.pt, imgsz 1280, conf = min(0.5, bicycle 0.3) then per-class
thresholds (bicycle 0.3, others 0.5), target classes person bicycle car motorbike bus truck dog cat horse (coco.names
spelling), model.track(persist=True, tracker=bytetrack.yaml), fp16 on CUDA, frames with no confirmed track id dropped
(as the node). One fresh model per seq, every frame in stamp order (offline: no frame skipped, unlike the timed node).
Input: final_inputs/kitti/<seq> (/cam2/camera/color/image_raw/compressed, /velodyne_points).
Output per seq: <out>/<seq>.csv  t_ns,x1,y1,x2,y2,class,score,track_id,img_t_ns  (t_ns = stamp of the nearest LiDAR scan;
a frame with no box gets one row with empty box and class).
Runs inside the jo_sim_sins container. usage: yolo2d_kitti_offline.py <inputs dir> <out dir> [seq ...]"""
import csv, os, sys, time
import cv2, numpy as np, torch, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, PointCloud2
from ultralytics import YOLO
from ament_index_python.packages import get_package_share_directory

SH = get_package_share_directory('sins')
NAMES = [l.strip() for l in open(os.path.join(SH, 'cfg/coco.names'))]
TARGET = ['person', 'bicycle', 'car', 'motorbike', 'bus', 'truck', 'dog', 'cat', 'horse']
IDS = [i for i, n in enumerate(NAMES) if n in TARGET]
THR, CLS_THR = 0.5, {'bicycle': 0.3}
DEV = 'cuda' if torch.cuda.is_available() else 'cpu'

def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    imgs, scans = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/cam2/camera/color/image_raw/compressed':
            m = deserialize_message(data, CompressedImage); imgs.append((m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, bytes(m.data)))
        elif topic == '/velodyne_points':
            m = deserialize_message(data, PointCloud2); scans.append(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)
    return sorted(imgs), np.array(sorted(scans), np.int64)

def main():
    src, out, seqs = sys.argv[1], sys.argv[2], sys.argv[3:] or [f'{i:04d}' for i in range(21)]
    os.makedirs(out, exist_ok=True)
    for s in seqs:
        t0 = time.time(); imgs, scans = read(os.path.join(src, s))
        model = YOLO(os.path.join(SH, 'weights/yolo26s-seg.pt'))
        rows, nbox, dmax = [], 0, 0
        for ti, data in imgs:
            k = int(np.argmin(np.abs(scans - ti))); t = int(scans[k]); dmax = max(dmax, abs(t - ti))
            img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            res = model.track(img, persist=True, tracker='bytetrack.yaml', classes=IDS, conf=min([THR, *CLS_THR.values()]),
                              imgsz=1280, device=DEV, quantize=16 if DEV == 'cuda' else None, verbose=False)[0]
            b = res.boxes; got = 0
            if b is not None and len(b) and b.id is not None:
                for tid, c, p, xy in zip(b.id.cpu().numpy().astype(int), b.cls.cpu().numpy().astype(int), b.conf.cpu().numpy(), b.xyxy.cpu().numpy()):
                    if p < CLS_THR.get(NAMES[c], THR): continue
                    rows.append([t, *[f'{v:.2f}' for v in xy], NAMES[c], f'{p:.4f}', tid, ti]); got += 1
            if not got: rows.append([t, '', '', '', '', '', '', -1, ti])
            nbox += got
        with open(os.path.join(out, f'{s}.csv'), 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['t_ns', 'x1', 'y1', 'x2', 'y2', 'class', 'score', 'track_id', 'img_t_ns']); w.writerows(rows)
        print(f'{s}: images {len(imgs)} scans {len(scans)} boxes {nbox} max |img-scan| {dmax / 1e6:.1f} ms  {time.time() - t0:.0f} s', flush=True)
    print('YOLO2D KITTI DONE', flush=True)

if __name__ == '__main__':
    main()
