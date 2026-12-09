# YOLO speed-up attempts, laptop RTX 4060 (9/12/2026)

1. **TensorRT 11.5 FP16** (tensorrt-cu13, installed in the jo_sim_sins container).
   - Engines are built from an FP16 ONNX export of yolo26s-seg (TRT 11 is strongly typed only), with the ultralytics metadata prepended. Files: container /home/ros/trt.
   - 317 lab frames (1947 + 1950, every 12th), predict only, conf 0.25, movable classes:

   | imgsz | PyTorch FP16 inference | TensorRT FP16 inference | Detection agreement |
   |---|---|---|---|
   | 640 (lab) | median 6.1 ms | 3.5 ms | 180/180 matched, box IoU median 0.997, max conf diff 0.046 |
   | 1280 (CODa) | 9.5 ms | 9.1 ms | 178/179 matched, 3 engine-only, box IoU median 0.953 (p10 0.913), max conf diff 0.185 |

   - **Verdict:** inference is not the bottleneck. TensorRT saves ≤2.6 ms and changes the outputs at 1280. Not adopted.
2. **Where the leaf time goes** (lab 1947, ages from the image stamp; new preprocessing diagnostic):
   - depth frame processing starts at ~50-57 ms (it is triggered at the scan arrival) and takes ~20 ms;
   - it then waits ~16 ms for the YOLO detections of its own instant;
   - the leaves are built and published in ~8 ms;
   - so the leaf is ready at ~95 ms, against ~60 ms for the LiDAR fusion. Even an instantaneous YOLO leaves the leaf ~18 ms late: hence the retro fusion (V6).
3. **outputs_first** (mask + detections before the annotated debug image): the detections arrive 6 ms earlier, but 3 of 3 runs fell into the leaf-sync stuck state (depth frames waiting ~400 ms, sync 0-9%); the baseline order did not, in 1 run. Reverted.
   - The stuck state is the resolvePendingLeaves backlog: when more than 4 frames are pending, ONE frame is forced out per call and the backlog stays at 4, so the leaves stay ~400 ms late.
   - Likely trigger: the mask ring lagging the detections (3.7 MB best-effort mask images), so mask_ok never holds.
   - The same state occurs under load on the lab PC (13/108 lab runs, no MOTA effect). Fix after the freeze.
